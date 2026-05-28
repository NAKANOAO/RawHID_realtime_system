// #include <chrono>
// #include <memory>
// #include <thread>
// #include <pthread.h> // 【追加】Linuxのスレッド制御用
// #include <sched.h>   // 【追加】スケジューラ設定用
// #include <rclcpp/rclcpp.hpp>
// #include <hidapi/hidapi.h>

// class RawHidReceiverNode : public rclcpp::Node {
// public:
//     RawHidReceiverNode() : Node("rawhid_receiver_node"), handle_(nullptr), is_running_(false){
//         if (hid_init() < 0) {
//             RCLCPP_ERROR(this->get_logger(), "Failed to initialize hidapi");
//             return;
//         }

//         handle_ = hid_open(0x16c0, 0x0486, NULL);
//         if (!handle_) {
//             RCLCPP_ERROR(this->get_logger(), "Failed to open Teensy Raw HID device. Check udev rules.");
//             return;
//         }

//         RCLCPP_INFO(this->get_logger(), "Teensy Raw HID device opened successfully.");

//         is_running_ = true;
//         receive_thread_ = std::thread(&RawHidReceiverNode::receiveLoop, this);
//     }

//     ~RawHidReceiverNode() {
//         is_running_ = false;
//         if (receive_thread_.joinable()) {
//             receive_thread_.join();
//         }
//         if (handle_) {
//             hid_close(handle_);
//         }
//         hid_exit();
//     }

// private:
//     void receiveLoop() {
//         // （CPUピン留めとSCHED_FIFOの設定はそのまま維持）
//         int target_cpu = 4;
//         cpu_set_t cpuset;
//         CPU_ZERO(&cpuset);
//         CPU_SET(target_cpu, &cpuset);
//         pthread_t current_thread = pthread_self();
//         pthread_setaffinity_np(current_thread, sizeof(cpu_set_t), &cpuset);

//         struct sched_param param;
//         param.sched_priority = 80;
//         pthread_setschedparam(current_thread, SCHED_FIFO, &param);

//         unsigned char buf[64];
//         uint32_t last_count = 0;
//         bool first_packet = true;

//         // 【修正①】ROS2のTimeではなく、C++標準のsteady_clockにする
//         auto last_time = std::chrono::steady_clock::now();

//         uint64_t packet_counter = 0;
//         double max_interval = 0.0;
//         double min_interval = 999999.0;
//         double total_interval = 0.0;
//         uint32_t total_missed = 0;

//         while (is_running_ && rclcpp::ok()) {
//             int res = hid_read(handle_, buf, sizeof(buf));
//             // 【修正②】ここもsteady_clockで超高速に直読み
//             auto current_time = std::chrono::steady_clock::now();

//             if (res < 0) {
//                 RCLCPP_ERROR(this->get_logger(), "Error reading from HID device");
//                 std::this_thread::sleep_for(std::chrono::milliseconds(100));
//                 continue;
//             } else if (res == 0) {
//                 continue;
//             }

//             uint32_t current_count = (buf[0] << 24) | (buf[1] << 16) | (buf[2] << 8) | buf[3];

//             if (first_packet) {
//                 first_packet = false;
//                 last_time = current_time;
//                 last_count = current_count;
//                 continue;
//             }

//             // 【修正③】時間の差分計算をstd::chronoのナノ秒ベースに変更
//             auto duration = std::chrono::duration_cast<std::chrono::nanoseconds>(current_time - last_time);
//             double delta_us = duration.count() / 1000.0;
//             uint32_t missed = current_count - last_count - 1;

//             total_interval += delta_us;
//             total_missed += missed;
//             if (delta_us > max_interval) max_interval = delta_us;
//             if (delta_us < min_interval) min_interval = delta_us;
//             packet_counter++;

//             if (packet_counter >= 8000) {
//                 double avg_interval = total_interval / packet_counter;
                
//                 // ここは1秒に1回しか通らないのでRCLCPP_INFOのままでOK
//                 RCLCPP_INFO(this->get_logger(), 
//                             "[1s Summary] Packets: %lu | Avg: %.2f us | Min: %.2f us | Max: %.2f us | Total Missed: %u",
//                             packet_counter, avg_interval, min_interval, max_interval, total_missed);

//                 packet_counter = 0;
//                 max_interval = 0.0;
//                 min_interval = 999999.0;
//                 total_interval = 0.0;
//                 total_missed = 0;
//             }

//             last_time = current_time;
//             last_count = current_count;
//         }
//     }

//     hid_device *handle_;
//     std::thread receive_thread_;
//     bool is_running_;
// };

// int main(int argc, char **argv) {
//     rclcpp::init(argc, argv);
//     auto node = std::make_shared<RawHidReceiverNode>();
//     rclcpp::spin(node);
//     rclcpp::shutdown();
//     return 0;
// }
#include <rclcpp/rclcpp.hpp>
#include <libusb-1.0/libusb.h>
#include <chrono>
#include <thread>
#include <atomic>
#include <pthread.h>
#include <sched.h>
#include <cstring>

#include <sys/mman.h>

// ========================================
// Teensy RawHID
// ========================================

#define TEENSY_VID 0x16C0
#define TEENSY_PID 0x0486

// lsusb -v で確認した実際のendpoint
#define INTERFACE_NUM 0
#define EP_IN  0x83
#define EP_OUT 0x04

#define PACKET_SIZE 64

class RawHidReceiverNode : public rclcpp::Node {
private:
    libusb_context* ctx_ = nullptr;
    libusb_device_handle* dev_handle_ = nullptr;
    libusb_transfer* transfer_ = nullptr;

    alignas(64) unsigned char rx_buffer_[PACKET_SIZE];

    std::thread event_thread_;
    std::atomic<bool> is_running_{true};

    bool first_packet_ = true;

    std::chrono::steady_clock::time_point last_time_;
    uint32_t last_count_ = 0;

    uint64_t packet_counter_ = 0;
    double max_interval_ = 0.0;
    double min_interval_ = 999999.0;
    double total_interval_ = 0.0;
    uint32_t total_missed_ = 0;

private:

    static void TransferCallback(libusb_transfer* transfer)
    {
        auto* self =
            static_cast<RawHidReceiverNode*>(transfer->user_data);

        switch (transfer->status)
        {
            case LIBUSB_TRANSFER_COMPLETED:
            {
                auto now = std::chrono::steady_clock::now();

                self->processPacket(
                    transfer->buffer,
                    transfer->actual_length,
                    now
                );

                break;
            }

            case LIBUSB_TRANSFER_CANCELLED:
                return;

            default:
            {
                RCLCPP_WARN(
                    self->get_logger(),
                    "Transfer error: %d",
                    transfer->status
                );
                break;
            }
        }

        if (self->is_running_.load())
        {
            int r = libusb_submit_transfer(transfer);

            if (r < 0)
            {
                RCLCPP_ERROR(
                    self->get_logger(),
                    "Failed to resubmit transfer: %s",
                    libusb_error_name(r)
                );
            }
        }
    }

    void processPacket(
        const unsigned char* buf,
        int length,
        const std::chrono::steady_clock::time_point& current_time)
    {
        if (length < 4)
        {
            return;
        }

        uint32_t current_count =
            (static_cast<uint32_t>(buf[0]) << 24) |
            (static_cast<uint32_t>(buf[1]) << 16) |
            (static_cast<uint32_t>(buf[2]) << 8)  |
            (static_cast<uint32_t>(buf[3]));

        if (first_packet_)
        {
            first_packet_ = false;
            last_time_ = current_time;
            last_count_ = current_count;

            RCLCPP_INFO(
                this->get_logger(),
                "First packet received: %u",
                current_count
            );

            return;
        }

        auto duration =
            std::chrono::duration_cast<std::chrono::nanoseconds>(
                current_time - last_time_);

        double delta_us =
            static_cast<double>(duration.count()) / 1000.0;

        uint32_t missed =
            current_count - last_count_ - 1;

        total_interval_ += delta_us;
        total_missed_ += missed;

        if (delta_us > max_interval_)
            max_interval_ = delta_us;

        if (delta_us < min_interval_)
            min_interval_ = delta_us;

        packet_counter_++;

        if (packet_counter_ >= 8000)
        {
            double avg_interval =
                total_interval_ / packet_counter_;

            RCLCPP_INFO(
                this->get_logger(),
                "[1s Summary] "
                "Packets: %lu | "
                "Avg: %.2f us | "
                "Min: %.2f us | "
                "Max: %.2f us | "
                "Missed: %u",
                packet_counter_,
                avg_interval,
                min_interval_,
                max_interval_,
                total_missed_
            );

            packet_counter_ = 0;
            max_interval_ = 0.0;
            min_interval_ = 999999.0;
            total_interval_ = 0.0;
            total_missed_ = 0;
        }

        last_time_ = current_time;
        last_count_ = current_count;
    }

    void eventLoop()
    {
        cpu_set_t cpuset;

        CPU_ZERO(&cpuset);
        CPU_SET(4, &cpuset);

        pthread_setaffinity_np(
            pthread_self(),
            sizeof(cpu_set_t),
            &cpuset
        );

        sched_param param{};
        param.sched_priority = 80;

        if (pthread_setschedparam(
                pthread_self(),
                SCHED_FIFO,
                &param) != 0)
        {
            RCLCPP_WARN(
                this->get_logger(),
                "Failed to set SCHED_FIFO "
                "(run with sudo)"
            );
        }

        RCLCPP_INFO(
            this->get_logger(),
            "Realtime USB event thread started"
        );

        while (is_running_.load())
        {
            timeval tv{};
            tv.tv_sec = 0;
            tv.tv_usec = 100000;

            libusb_handle_events_timeout_completed(
                ctx_,
                &tv,
                nullptr
            );
        }
    }

public:

    RawHidReceiverNode()
        : Node("rawhid_receiver_node")
    {
        int r = libusb_init(&ctx_);

        if (r < 0)
        {
            throw std::runtime_error(
                "libusb_init failed");
        }

        libusb_set_option(
            ctx_,
            LIBUSB_OPTION_LOG_LEVEL,
            LIBUSB_LOG_LEVEL_INFO
        );

        dev_handle_ =
            libusb_open_device_with_vid_pid(
                ctx_,
                TEENSY_VID,
                TEENSY_PID
            );

        if (!dev_handle_)
        {
            throw std::runtime_error(
                "Teensy RawHID device not found");
        }

        RCLCPP_INFO(
            this->get_logger(),
            "Teensy RawHID opened"
        );

        if (libusb_kernel_driver_active(
                dev_handle_,
                INTERFACE_NUM) == 1)
        {
            RCLCPP_INFO(
                this->get_logger(),
                "Detaching kernel driver"
            );

            libusb_detach_kernel_driver(
                dev_handle_,
                INTERFACE_NUM
            );
        }

        r = libusb_claim_interface(
            dev_handle_,
            INTERFACE_NUM
        );

        if (r < 0)
        {
            throw std::runtime_error(
                std::string("claim_interface failed: ") +
                libusb_error_name(r));
        }

        RCLCPP_INFO(
            this->get_logger(),
            "Interface claimed"
        );

        transfer_ = libusb_alloc_transfer(0);

        if (!transfer_)
        {
            throw std::runtime_error(
                "alloc_transfer failed");
        }

        std::memset(rx_buffer_, 0, sizeof(rx_buffer_));

        libusb_fill_interrupt_transfer(
            transfer_,
            dev_handle_,
            EP_IN,
            rx_buffer_,
            PACKET_SIZE,
            TransferCallback,
            this,
            0
        );

        r = libusb_submit_transfer(transfer_);

        if (r < 0)
        {
            throw std::runtime_error(
                std::string("submit_transfer failed: ") +
                libusb_error_name(r));
        }

        RCLCPP_INFO(
            this->get_logger(),
            "Initial transfer submitted"
        );

        event_thread_ =
            std::thread(
                &RawHidReceiverNode::eventLoop,
                this
            );
    }

    ~RawHidReceiverNode() override
    {
        is_running_.store(false);

        if (transfer_)
        {
            libusb_cancel_transfer(transfer_);
        }

        if (event_thread_.joinable())
        {
            event_thread_.join();
        }

        if (transfer_)
        {
            libusb_free_transfer(transfer_);
        }

        if (dev_handle_)
        {
            libusb_release_interface(
                dev_handle_,
                INTERFACE_NUM
            );

            libusb_attach_kernel_driver(
                dev_handle_,
                INTERFACE_NUM
            );

            libusb_close(dev_handle_);
        }

        if (ctx_)
        {
            libusb_exit(ctx_);
        }

        RCLCPP_INFO(
            this->get_logger(),
            "Shutdown complete"
        );
    }
};

int main(int argc, char** argv)
{

    // メモリ固定
    if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0)
    {
        perror("mlockall failed");
    }
    rclcpp::init(argc, argv);

    auto node =
        std::make_shared<RawHidReceiverNode>();

    rclcpp::spin(node);

    rclcpp::shutdown();

    return 0;
}