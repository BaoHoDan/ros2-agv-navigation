#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int8.hpp" 
#include <sensor_msgs/msg/imu.hpp>
#include <chrono>
#include <cmath>
#include <fcntl.h>
#include <unistd.h>
#include <linux/i2c-dev.h>
#include <sys/ioctl.h>
#include <cstring>

#define MPU6050_ADDR 0x68
#define QMC5883L_ADDR 0x0D

using namespace std::chrono_literals;

class IMUPublisher : public rclcpp::Node
{
public:
    IMUPublisher() : Node("imu_node")
    {
        publisher_ = this->create_publisher<sensor_msgs::msg::Imu>("imu/data", 10);
        pub_status_ = this->create_publisher<std_msgs::msg::Int8>("imu/status", 10);
        timer_ = this->create_wall_timer(20ms, std::bind(&IMUPublisher::timer_callback, this));
        
        i2c_fd_ = open("/dev/i2c-1", O_RDWR);
        if (i2c_fd_ < 0) {
            RCLCPP_ERROR(this->get_logger(), "Không thể mở bus I2C trên Pi 4!");
            rclcpp::shutdown();
        }

        configure_mpu6050();
        configure_qmc5883L();

        publish_status(0);
        calibrate_static();
        
        start_time_ = std::chrono::steady_clock::now();
        node_start_time_ = std::chrono::steady_clock::now();
    }

    ~IMUPublisher() {
        close(i2c_fd_);
    }

private:
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
    int i2c_fd_;
    std::chrono::steady_clock::time_point start_time_;
    bool first_run_ = true;

    rclcpp::Publisher<std_msgs::msg::Int8>::SharedPtr pub_status_;
    int calib_step = 0; 

    int mag_calib_count = 0;
    const int MAG_CALIB_SAMPLES = 1500; 

    // Biến Madgwick AHRS
    float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f;
    float gyro_offset_x = 0.0f, gyro_offset_y = 0.0f, gyro_offset_z = 0.0f;
    float accel_offset_x = 0.0f, accel_offset_y = 0.0f, accel_offset_z = 0.0f;
    float mag_offset_x = 0, mag_offset_y = 0;
    float mag_scale_x = 1.0, mag_scale_y = 1.0;
    float mx_min = 32767, mx_max = -32768;
    float my_min = 32767, my_max = -32768;
    float yaw_offset_ = 0.0f; 
    bool yaw_offset_set_ = false;
    std::chrono::steady_clock::time_point node_start_time_;

    void write_register(uint8_t device_addr, uint8_t reg, uint8_t val) {
        ioctl(i2c_fd_, I2C_SLAVE, device_addr);
        uint8_t buf[2] = {reg, val};
        write(i2c_fd_, buf, 2);
    }

    void configure_mpu6050() {
        ioctl(i2c_fd_, I2C_SLAVE, MPU6050_ADDR);
        write_register(MPU6050_ADDR, 0x6B, 0x00);  
        write_register(MPU6050_ADDR, 0x1A, 0x03);  // ĐÃ THÊM: Lọc thông thấp DLPF = 42Hz (Giảm nhiễu rung)
        write_register(MPU6050_ADDR, 0x1B, 0x00);  // Gyro ±250 deg/s
        write_register(MPU6050_ADDR, 0x1C, 0x00);  // Accel ±4g
        write_register(MPU6050_ADDR, 0x37, 0x02);  // Enable I2C bypass cho QMC5883L
    }

    void configure_qmc5883L() {
        ioctl(i2c_fd_, I2C_SLAVE, QMC5883L_ADDR);
        write_register(QMC5883L_ADDR, 0x0B, 0x01);
        rclcpp::sleep_for(10ms);
        write_register(QMC5883L_ADDR, 0x09, 0x1D); // Continuous mode, 50Hz
    }

    void calibrate_static() {
        calibrate_gyro();
        calibrate_accel();
        calib_step = 1; 
        RCLCPP_INFO(this->get_logger(), "Xong calib tĩnh. Chờ robot xoay để calib Mag...");
    }

    void calibrate_gyro() {
        float sum_gx = 0, sum_gy = 0, sum_gz = 0;
        float gx, gy, gz;
        RCLCPP_INFO(this->get_logger(), "Đang hiệu chuẩn Gyro... HÃY ĐỂ ROBOT ĐỨNG YÊN!");
        for (int i = 0; i < 2000; ++i) {
            read_gyro_raw(gx, gy, gz);
            sum_gx += gx; sum_gy += gy; sum_gz += gz;
            usleep(5000); 
        }
        gyro_offset_x = sum_gx / 2000;
        gyro_offset_y = sum_gy / 2000;
        gyro_offset_z = sum_gz / 2000;
        RCLCPP_INFO(this->get_logger(), "Gyro Calibrated!");
    }

    void calibrate_accel() {
        float sum_ax = 0, sum_ay = 0, sum_az = 0;
        float ax, ay, az;
        RCLCPP_INFO(this->get_logger(), "Đang hiệu chuẩn Accelerometer... HÃY ĐỂ ROBOT ĐỨNG YÊN!");
        for (int i = 0; i < 2000; ++i) {
            read_accel_raw(ax, ay, az);
            sum_ax += ax; sum_ay += ay; sum_az += az;
            usleep(5000);
        }
        accel_offset_x = sum_ax / 2000;
        accel_offset_y = sum_ay / 2000;
        accel_offset_z = (sum_az / 2000) - 1.0f;
        RCLCPP_INFO(this->get_logger(), "Accelerometer Calibrated!");
    }

    void finish_mag_calibration() {
        if (mx_max <= mx_min || my_max <= my_min) return;

        mag_offset_x = (mx_max + mx_min) / 2.0f;
        mag_offset_y = (my_max + my_min) / 2.0f;

        float avg_delta_x = (mx_max - mx_min) / 2.0f;
        float avg_delta_y = (my_max - my_min) / 2.0f;
        float avg_delta = (avg_delta_x + avg_delta_y) / 2.0f; // ĐỔI THÀNH / 2.0f

        mag_scale_x = avg_delta / avg_delta_x;
        mag_scale_y = avg_delta / avg_delta_y;

        calib_step = 3; 
        start_time_ = std::chrono::steady_clock::now();
        
        node_start_time_ = std::chrono::steady_clock::now(); 

        first_run_ = true;
        yaw_offset_set_ = false; 

        RCLCPP_INFO(this->get_logger(), "--- MAG CALIBRATION DONE ---");
    }

    void read_gyro_raw(float &gx, float &gy, float &gz) {
        ioctl(i2c_fd_, I2C_SLAVE, MPU6050_ADDR);
        uint8_t reg = 0x43; uint8_t data[6];
        write(i2c_fd_, &reg, 1); read(i2c_fd_, data, 6);
        gx = (int16_t)((data[0] << 8) | data[1]) / 131.0f * (M_PI / 180.0f);
        gy = (int16_t)((data[2] << 8) | data[3]) / 131.0f * (M_PI / 180.0f);
        gz = (int16_t)((data[4] << 8) | data[5]) / 131.0f * (M_PI / 180.0f);
    }

    void read_accel_raw(float &ax, float &ay, float &az) {
        ioctl(i2c_fd_, I2C_SLAVE, MPU6050_ADDR);
        uint8_t reg = 0x3B; uint8_t data[6];
        write(i2c_fd_, &reg, 1); read(i2c_fd_, data, 6);
        ax = (int16_t)((data[0] << 8) | data[1]) / 16384.0f;
        ay = (int16_t)((data[2] << 8) | data[3]) / 16384.0f;
        az = (int16_t)((data[4] << 8) | data[5]) / 16384.0f;
    }

    bool read_mag_raw(float &mx, float &my, float &mz) {
        ioctl(i2c_fd_, I2C_SLAVE, QMC5883L_ADDR);
        uint8_t reg = 0x00; uint8_t data[6]; 
        if (write(i2c_fd_, &reg, 1) != 1 || read(i2c_fd_, data, 6) != 6) return false;
        mx = (int16_t)(data[0] | (data[1] << 8));
        my = (int16_t)(data[2] | (data[3] << 8));
        mz = (int16_t)(data[4] | (data[5] << 8));
        return true;
    }

    bool read_gyro(float &gx, float &gy, float &gz) {
        read_gyro_raw(gx, gy, gz);
        gx -= gyro_offset_x; gy -= gyro_offset_y; gz -= gyro_offset_z;

        if (std::abs(gx) < 0.015) gx = 0;
        if (std::abs(gy) < 0.015) gy = 0;
        if (std::abs(gz) < 0.015) gz = 0;

        return true;
    }

    bool read_accel(float &ax, float &ay, float &az) {
        read_accel_raw(ax, ay, az);
        ax -= accel_offset_x; ay -= accel_offset_y; az -= accel_offset_z;
        return true;
    }

    void timer_callback() {
        float gx, gy, gz, ax, ay, az, mx, my, mz;

        if (!read_gyro(gx, gy, gz) || !read_accel(ax, ay, az) || !read_mag_raw(mx, my, mz)) return;

        if (calib_step == 1) {
            publish_status(1);
            if (mx < mx_min) mx_min = mx; if (mx > mx_max) mx_max = mx;
            if (my < my_min) my_min = my; if (my > my_max) my_max = my;
            // Thêm cho trục Z nếu cần, nhưng quan trọng nhất là X-Y cho Yaw
            mag_calib_count++;
            if (mag_calib_count % 50 == 0) RCLCPP_INFO(this->get_logger(), "Đang thu thập Mag...");
            if (mag_calib_count >= MAG_CALIB_SAMPLES) finish_mag_calibration();
            return; 
        }

        if (calib_step == 3) { 
            publish_status(3);

            auto now = std::chrono::steady_clock::now();
            float dt = std::chrono::duration<float>(now - start_time_).count();
            start_time_ = now;
            if (first_run_ || dt <= 0.0f || dt > 0.1f) { dt = 0.02f; first_run_ = false; }

            // 3. LA BÀN CAN THIỆP (COMPLEMENTARY FILTER)
            // Lấy mx, my sau khi đã trừ offset (vẫn cần 1 chút calib hard-iron tĩnh để mx, my cân bằng)
            float mx_cal = (mx - mag_offset_x) * mag_scale_x;
            float my_cal = (my - mag_offset_y) * mag_scale_y;
            // float mz_cal = (mz - mag_offset_z) * mag_scale_z;

            // 2. CHẠY MADGWICK 9 TRỤC 
            // Beta thấp (0.01-0.04) để tin vào Gyro khi di chuyển và Mag khi đứng yên
            //MadgwickAHRSupdate9Axis(gx, gy, gz, ax, ay, az, mx_cal, my_cal, mz_cal, 0.1f, dt);

            MadgwickAHRSupdateIMU(gx, gy, gz, ax, ay, az, 0.015f, dt);
            
            // 2. Tính Yaw, Pitch, Roll từ Quaternion 6 trục (Radian)
            float roll  = std::atan2(2.0f * (q0 * q1 + q2 * q3), 1.0f - 2.0f * (q1 * q1 + q2 * q2));
            float pitch = std::asin(2.0f * (q0 * q2 - q3 * q1));
            float yaw   = std::atan2(2.0f * (q0 * q3 + q1 * q2), 1.0f - 2.0f * (q2 * q2 + q3 * q3));

            // ĐIỀU KIỆN KÉO GÓC: Xe phải đứng im (gz nhỏ) VÀ xe phải đang ở trên mặt phẳng (pitch, roll nhỏ)
            if (std::abs(gz) < 0.02f && std::abs(roll) < 0.05f && std::abs(pitch) < 0.05f) {
                
                // Tính góc La bàn (Radian)
                float heading = std::atan2(my_cal, mx_cal); 
                
                float error = heading - yaw;

                // Chuẩn hóa lỗi về khoảng [-PI, PI]
                while (error > M_PI)  error -= 2.0f * M_PI;
                while (error < -M_PI) error += 2.0f * M_PI;

                // Kéo góc Yaw của 6 trục từ từ về hướng La bàn (Hệ số kéo siêu nhỏ 0.005 để không bị giật)
                yaw += 0.005f * error;
            }

            // 4. KHỞI TẠO ĐIỂM 0 CHO ROBOT LÚC BẬT MÁY (Tránh việc xe xuất phát ở hướng ngẫu nhiên)
            float elapsed = std::chrono::duration<float>(now - node_start_time_).count(); // Đảm bảo bạn có khai báo node_start_time_ ở hàm init
            if (!yaw_offset_set_ && elapsed > 3.0f) { // Chờ 3s cho Gyro và Mag ổn định
                yaw_offset_ = yaw;
                yaw_offset_set_ = true;
                RCLCPP_INFO(this->get_logger(), "Đã chốt góc Zero ban đầu!");
            }

            // NẾU CHƯA CHỐT XONG GÓC ZERO -> KHÔNG PUBLISH GÌ CẢ ĐỂ BẢO VỆ EKF
            if (!yaw_offset_set_) {
                return; 
            }

            // Trừ đi offset để robot luôn nhìn thẳng = 0 độ
            float final_yaw = yaw - yaw_offset_;

            // Chuẩn hóa lại [-PI, PI]
            while (final_yaw > M_PI)  final_yaw -= 2.0f * M_PI;
            while (final_yaw < -M_PI) final_yaw += 2.0f * M_PI;

            // float yaw_deg   = final_yaw * 180.0f / M_PI;
            // RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 250,
            //      "Yaw: %6.2f",  yaw_deg);

            // Biến đổi (Roll, Pitch, final_yaw) quay ngược lại thành (w, x, y, z)
            float cy = std::cos(final_yaw * 0.5f);
            float sy = std::sin(final_yaw * 0.5f);
            float cp = std::cos(pitch * 0.5f);
            float sp = std::sin(pitch * 0.5f);
            float cr = std::cos(roll * 0.5f);
            float sr = std::sin(roll * 0.5f);

            // 3. ĐÓNG GÓI MESSAGE
            auto msg = sensor_msgs::msg::Imu();
            msg.header.stamp = this->get_clock()->now();
            msg.header.frame_id = "imu_link";

            msg.orientation.w = cr * cp * cy + sr * sp * sy;
            msg.orientation.x = sr * cp * cy - cr * sp * sy;
            msg.orientation.y = cr * sp * cy + sr * cp * sy;
            msg.orientation.z = cr * cp * sy - sr * sp * cy;

            // msg.orientation.w = q0; msg.orientation.x = q1;
            // msg.orientation.y = q2; msg.orientation.z = q3;

            msg.linear_acceleration.x = ax * 9.80665;
            msg.linear_acceleration.y = ay * 9.80665;
            msg.linear_acceleration.z = az * 9.80665;
            msg.angular_velocity.x = gx;
            msg.angular_velocity.y = gy;
            msg.angular_velocity.z = gz;

            publisher_->publish(msg);
        } 
    }

    // --- Thuật toán Madgwick 9 TRỤC ĐẦY ĐỦ ---
    void MadgwickAHRSupdate9Axis(float gx, float gy, float gz, float ax, float ay, float az, float mx, float my, float mz, float beta, float dt) {
        float recipNorm;
        float s0, s1, s2, s3;
        float qDot1, qDot2, qDot3, qDot4;
        float hx, hy;
        float _2q0mx, _2q0my, _2q0mz, _2q1mx, _2bx, _2bz, _4bx, _4bz, _2q0, _2q1, _2q2, _2q3, _2q0q2, _2q2q3;
        float q0q0, q0q1, q0q2, q0q3, q1q1, q1q2, q1q3, q2q2, q2q3, q3q3;

        // Rate of change of quaternion from gyroscope
        qDot1 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
        qDot2 = 0.5f * (q0 * gx + q2 * gz - q3 * gy);
        qDot3 = 0.5f * (q0 * gy - q1 * gz + q3 * gx);
        qDot4 = 0.5f * (q0 * gz + q1 * gy - q2 * gx);

        // Compute feedback only if accelerometer measurement valid
        if(!((ax == 0.0f) && (ay == 0.0f) && (az == 0.0f))) {
            recipNorm = 1.0f / sqrt(ax * ax + ay * ay + az * az);
            ax *= recipNorm; ay *= recipNorm; az *= recipNorm;

            recipNorm = 1.0f / sqrt(mx * mx + my * my + mz * mz);
            mx *= recipNorm; my *= recipNorm; mz *= recipNorm;

            // Auxiliary variables to avoid repeated arithmetic
            _2q0mx = 2.0f * q0 * mx; _2q0my = 2.0f * q0 * my; _2q0mz = 2.0f * q0 * mz;
            _2q1mx = 2.0f * q1 * mx; _2q0 = 2.0f * q0; _2q1 = 2.0f * q1;
            _2q2 = 2.0f * q2; _2q3 = 2.0f * q3; _2q0q2 = 2.0f * q0 * q2;
            _2q2q3 = 2.0f * q2 * q3; q0q0 = q0 * q0; q0q1 = q0 * q1;
            q0q2 = q0 * q2; q0q3 = q0 * q3; q1q1 = q1 * q1;
            q1q2 = q1 * q2; q1q3 = q1 * q3; q2q2 = q2 * q2;
            q2q3 = q2 * q3; q3q3 = q3 * q3;

            // Reference direction of Earth's magnetic field
            hx = mx * q0q0 - _2q0my * q3 + _2q0mz * q2 + mx * q1q1 + _2q1 * my * q2 + _2q1 * mz * q3 - mx * q2q2 - mx * q3q3;
            hy = _2q0mx * q3 + my * q0q0 - _2q0mz * q1 + _2q1mx * q2 - my * q1q1 + my * q2q2 + _2q2 * mz * q3 - my * q3q3;
            _2bx = sqrt(hx * hx + hy * hy);
            _2bz = -_2q0mx * q2 + _2q0my * q1 + mz * q0q0 + _2q1mx * q3 - mz * q1q1 + _2q2 * my * q3 - mz * q2q2 + mz * q3q3;
            _4bx = 2.0f * _2bx; _4bz = 2.0f * _2bz;

            // Gradient decent algorithm corrective step
            s0 = -_2q2 * (2.0f * q1q3 - _2q0q2 - ax) + _2q1 * (2.0f * q0q1 + _2q2q3 - ay) - _2bz * q2 * (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx) + (-_2bx * q3 + _2bz * q1) * (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my) + _2bx * q2 * (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);
            s1 = _2q3 * (2.0f * q1q3 - _2q0q2 - ax) + _2q0 * (2.0f * q0q1 + _2q2q3 - ay) - 4.0f * q1 * (1 - 2.0f * q1q1 - 2.0f * q2q2 - az) + _2bz * q3 * (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx) + (_2bx * q2 + _2bz * q0) * (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my) + (_2bx * q3 - _4bz * q1) * (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);
            s2 = -_2q0 * (2.0f * q1q3 - _2q0q2 - ax) + _2q3 * (2.0f * q0q1 + _2q2q3 - ay) - 4.0f * q2 * (1 - 2.0f * q1q1 - 2.0f * q2q2 - az) + (-_4bx * q2 - _2bz * q0) * (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx) + (_2bx * q1 + _2bz * q3) * (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my) + (_2bx * q0 - _4bz * q2) * (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);
            s3 = _2q1 * (2.0f * q1q3 - _2q0q2 - ax) + _2q2 * (2.0f * q0q1 + _2q2q3 - ay) + (-_4bx * q3 + _2bz * q1) * (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx) + (-_2bx * q0 + _2bz * q2) * (_2bx * (q1q2 - q0q3) + _2bz * (0.5f - q1q1 - q2q2) - my) + _2bx * q1 * (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);
            
            recipNorm = 1.0f / sqrt(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3); // normalise step magnitude
            s0 *= recipNorm; s1 *= recipNorm; s2 *= recipNorm; s3 *= recipNorm;

            // Apply feedback step
            qDot1 -= beta * s0; qDot2 -= beta * s1; qDot3 -= beta * s2; qDot4 -= beta * s3;
        }

        // Integrate rate of change of quaternion to yield quaternion
        q0 += qDot1 * dt; q1 += qDot2 * dt; q2 += qDot3 * dt; q3 += qDot4 * dt;

        // Normalise quaternion
        recipNorm = 1.0f / sqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
        q0 *= recipNorm; q1 *= recipNorm; q2 *= recipNorm; q3 *= recipNorm;
    }

    // --- Thuật toán Madgwick 6 TRỤC (Chỉ dùng Accel và Gyro) ---
    void MadgwickAHRSupdateIMU(float gx, float gy, float gz, float ax, float ay, float az, float beta, float dt) {
        float recipNorm;
        float s0, s1, s2, s3;
        float qDot1, qDot2, qDot3, qDot4;
        float _2q0, _2q1, _2q2, _2q3, _4q0, _4q1, _4q2 ,_8q1, _8q2, q0q0, q1q1, q2q2, q3q3;

        qDot1 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
        qDot2 = 0.5f * (q0 * gx + q2 * gz - q3 * gy);
        qDot3 = 0.5f * (q0 * gy - q1 * gz + q3 * gx);
        qDot4 = 0.5f * (q0 * gz + q1 * gy - q2 * gx);

        if(!((ax == 0.0f) && (ay == 0.0f) && (az == 0.0f))) {
            recipNorm = 1.0f / sqrt(ax * ax + ay * ay + az * az);
            ax *= recipNorm; ay *= recipNorm; az *= recipNorm;

            _2q0 = 2.0f * q0; _2q1 = 2.0f * q1; _2q2 = 2.0f * q2; _2q3 = 2.0f * q3;
            _4q0 = 4.0f * q0; _4q1 = 4.0f * q1; _4q2 = 4.0f * q2; _8q1 = 8.0f * q1; _8q2 = 8.0f * q2;
            q0q0 = q0 * q0; q1q1 = q1 * q1; q2q2 = q2 * q2; q3q3 = q3 * q3;

            s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay;
            s1 = _4q1 * q3q3 - _2q3 * ax + 4.0f * q0q0 * q1 - _2q0 * ay - _4q1 + _8q1 * q1q1 + _8q1 * q2q2 + _4q1 * az;
            s2 = 4.0f * q0q0 * q2 + _2q0 * ax + _4q2 * q3q3 - _2q3 * ay - _4q2 + _8q2 * q1q1 + _8q2 * q2q2 + _4q2 * az;
            s3 = 4.0f * q1q1 * q3 - _2q1 * ax + 4.0f * q2q2 * q3 - _2q2 * ay;
            
            recipNorm = 1.0f / sqrt(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3);
            s0 *= recipNorm; s1 *= recipNorm; s2 *= recipNorm; s3 *= recipNorm;

            qDot1 -= beta * s0; qDot2 -= beta * s1; qDot3 -= beta * s2; qDot4 -= beta * s3;
        }

        q0 += qDot1 * dt;
        q1 += qDot2 * dt;
        q2 += qDot3 * dt;
        q3 += qDot4 * dt;

        recipNorm = 1.0f / sqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
        q0 *= recipNorm; q1 *= recipNorm; q2 *= recipNorm; q3 *= recipNorm;
    }

    void publish_status(int8_t status) {
        auto msg = std_msgs::msg::Int8();
        msg.data = status;
        pub_status_->publish(msg);
    }
};

int main(int argc, char *argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<IMUPublisher>());
    rclcpp::shutdown();
    return 0;
}