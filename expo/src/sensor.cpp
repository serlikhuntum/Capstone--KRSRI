#include <iostream>
#include <thread>
#include <mutex>
#include <ros/ros.h>
#include <std_msgs/UInt16MultiArray.h>
#include <std_msgs/Int32MultiArray.h>
#include <std_msgs/Int32.h>
#include <sensor_msgs/Imu.h>
#include <cstring>
#include <fcntl.h>
#include <iomanip>
#include <sstream>
#include <unistd.h>
#include <sys/ioctl.h>
#include <linux/i2c-dev.h>
#include <JetsonGPIO.h>
#include <signal.h>
#include "std_msgs/Float32.h"
#include <cmath>
#include <chrono>
#include <std_msgs/Float32MultiArray.h>
#include <functional>
#include "ads1115_foot.h"
#include "../include/foot_runner.h"
// VL53L0X
#define VL53L0X_DEFAULT_ADDRESS 0x29
#define LOX1_ADDRESS 0x30
#define LOX2_ADDRESS 0x32
#define LOX3_ADDRESS 0x34
#define LOX4_ADDRESS 0x36
#define SHT_LOX1 21
#define SHT_LOX2 20
#define SHT_LOX3 16
#define SHT_LOX4 19
 
// BNO055
#define BNO055_ADDRESS 0x28
#define BNO055_OPR_MODE_ADDR 0x3D
#define BNO055_EULER_H_ADDR 0x1A
#define BNO055_EULER_R_ADDR 0x1C
#define BNO055_EULER_P_ADDR 0x1E
 
// Servo
#define PCA9685_I2C_ADDR 0x40
#define MODE1 0x00
#define PRESCALE 0xFE
#define LED0_ON_L 0x06
 
// Error threshold and reset parameters
#define MAX_CONSECUTIVE_ERRORS 3
#define RESET_TIMEOUT_MS 5000
#define SENSOR_TIMEOUT_MS 1000
// ID KHUSUS UNTUK LOGGING
#define ID_BNO055 99
#define ID_SERVO  100
// Pin FISIK 37 pada Jetson Nano adalah BCM GPIO 26.
#define IR_PIN 26
#define IR_PIN_2 6
int file;
static volatile bool keep_running = true;
std::mutex i2c_mutex;
 
// Structure to track sensor health
struct SensorHealth {
    int consecutive_errors;
    std::chrono::steady_clock::time_point last_success;
    std::chrono::steady_clock::time_point last_reset;
    bool needs_reset;
    int file_descriptor;
    
    SensorHealth() : consecutive_errors(0), needs_reset(false), file_descriptor(-1) {
        last_success = std::chrono::steady_clock::now();
        last_reset = std::chrono::steady_clock::now();
    }
};
 
// Global sensor health tracking
SensorHealth vl53l0x_health[4];
SensorHealth bno055_health;
SensorHealth servo_health;
 
void signalHandler(int signal)
{
    keep_running = false;
    std::cout << "Signal " << signal << " received. Cleaning up GPIO..." << std::endl;
    GPIO::cleanup();
}
 
int i2c_init(const char *i2c_device, uint8_t address)
{
    int file = open(i2c_device, O_RDWR);
    if (file < 0)
    {
        std::cerr << "Gagal membuka I2C device: " << i2c_device << std::endl;
        return -1;
    }
    if (ioctl(file, I2C_SLAVE, address) < 0)
    {
        std::cerr << "Gagal mengakses sensor pada alamat: " << static_cast<int>(address) << std::endl;
        close(file);
        return -1;
    }
    return file;
}
 
bool write_register_safe(int file, uint8_t reg, uint8_t value)
{
    uint8_t buffer[2] = {reg, value};
    if (write(file, buffer, 2) != 2)
    {
        std::cerr << "Gagal menulis " << static_cast<int>(value) << " ke register " << static_cast<int>(reg) << std::endl;
        return false;
    }
    return true;
}
 
bool read_register_safe(int file, uint8_t reg, uint8_t &value)
{
    if (write(file, &reg, 1) != 1)
    {
        std::cerr << "Gagal menulis ke register!" << std::endl;
        return false;
    }
    if (read(file, &value, 1) != 1)
    {
        std::cerr << "Gagal membaca register!" << std::endl;
        return false;
    }
    return true;
}
 
void write_register(int file, uint8_t reg, uint8_t value)
{
    write_register_safe(file, reg, value);
}
 
uint8_t read_register(int file, uint8_t reg)
{
    uint8_t value;
    read_register_safe(file, reg, value);
    return value;
}
 
// Function to check if sensor is responsive
bool is_sensor_responsive(int file, uint8_t test_reg = 0x00)
{
    uint8_t value;
    return read_register_safe(file, test_reg, value);
}
static bool ref_calibration(int fd, uint8_t vhv_byte)
{
    write_register_safe(fd, 0x00, 0x01 | vhv_byte);
    for (int t = 0; t < 100; t++)
    {
        uint8_t st = 0;
        read_register_safe(fd, 0x13, st);
        if (st & 0x07)
        {
            write_register_safe(fd, 0x0B, 0x01);   // clear interrupt
            write_register_safe(fd, 0x00, 0x00);
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    write_register_safe(fd, 0x00, 0x00);
    return false;
}
 
bool calibrate_vl53l0x(int fd)
{
    // aktifkan interrupt "sample ready"
    write_register_safe(fd, 0x0A, 0x04);
    uint8_t hv = 0;
    read_register_safe(fd, 0x84, hv);
    write_register_safe(fd, 0x84, hv & ~0x10);
    write_register_safe(fd, 0x0B, 0x01);
 
    write_register_safe(fd, 0x01, 0x01);           // VHV calibration
    if (!ref_calibration(fd, 0x40)) return false;
 
    write_register_safe(fd, 0x01, 0x02);           // phase calibration
    if (!ref_calibration(fd, 0x00)) return false;
 
    write_register_safe(fd, 0x01, 0xE8);           // kembalikan sequence config
    return true;
}
// Function to reset VL53L0X sensor
bool reset_vl53l0x_sensor(int sensor_id, int gpio_pin, uint8_t new_address)
{
    std::cout << "Resetting VL53L0X sensor " << sensor_id + 1 << "..." << std::endl;
    
    // Close existing file descriptor
    if (vl53l0x_health[sensor_id].file_descriptor >= 0)
    {
        close(vl53l0x_health[sensor_id].file_descriptor);
        vl53l0x_health[sensor_id].file_descriptor = -1;
    }
    
    // Hardware reset
    GPIO::output(gpio_pin, GPIO::LOW);
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    GPIO::output(gpio_pin, GPIO::HIGH);
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
 
    // Re-initialize sensor
    int file = i2c_init("/dev/i2c-1", VL53L0X_DEFAULT_ADDRESS);
    if (file >= 0)
    {
        if (write_register_safe(file, 0x8A, new_address))
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            close(file);
            
            // Open with new address
            file = i2c_init("/dev/i2c-1", new_address);
            if (file >= 0)
            {
                // Recalibrate
                if (write_register_safe(file, 0x002E, 0x01) && calibrate_vl53l0x(file))
                {
                    std::this_thread::sleep_for(std::chrono::milliseconds(100));
                    vl53l0x_health[sensor_id].file_descriptor = file;
                    vl53l0x_health[sensor_id].consecutive_errors = 0;
                    vl53l0x_health[sensor_id].needs_reset = false;
                    vl53l0x_health[sensor_id].last_reset = std::chrono::steady_clock::now();
                    std::cout << "VL53L0X sensor " << sensor_id + 1 << " reset successfully!" << std::endl;
                    return true;
                }
            }
        }
        close(file);
    }
    
    std::cout << "Failed to reset VL53L0X sensor " << sensor_id + 1 << std::endl;
    return false;
}
 
// Function to reset BNO055 sensor
bool reset_bno055_sensor()
{
    std::cout << "Resetting BNO055 sensor..." << std::endl;
    
    // Close existing connection
    if (bno055_health.file_descriptor >= 0)
    {
        close(bno055_health.file_descriptor);
        bno055_health.file_descriptor = -1;
    }
    
    // Re-initialize
    int fd = i2c_init("/dev/i2c-1", BNO055_ADDRESS);
    if (fd >= 0)
    {
        // Set to NDOF mode
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        if (write_register_safe(fd, BNO055_OPR_MODE_ADDR, 0x08))
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            bno055_health.file_descriptor = fd;
            bno055_health.consecutive_errors = 0;
            bno055_health.needs_reset = false;
            bno055_health.last_reset = std::chrono::steady_clock::now();
            std::cout << "BNO055 sensor reset successfully!" << std::endl;
            return true;
        }
        close(fd);
    }
    
    std::cout << "Failed to reset BNO055 sensor" << std::endl;
    return false;
}
 
// Function to reset servo controller
bool reset_servo_controller()
{
    std::cout << "Resetting servo controller..." << std::endl;
    
    // Close existing connection
    if (servo_health.file_descriptor >= 0)
    {
        close(servo_health.file_descriptor);
        servo_health.file_descriptor = -1;
    }
    
    // Re-initialize
    int fd = i2c_init("/dev/i2c-1", PCA9685_I2C_ADDR);
    if (fd >= 0)
    {
        // Set PWM frequency
        uint8_t oldmode = 0x10;
        if (write_register_safe(fd, MODE1, oldmode))
        {
            uint8_t prescale = static_cast<uint8_t>(std::round(25000000.0 / (4096.0 * 50.0)) - 1);
            if (write_register_safe(fd, PRESCALE, prescale))
            {
                if (write_register_safe(fd, MODE1, 0x00))
                {
                    usleep(500);
                    if (write_register_safe(fd, MODE1, 0xA1))
                    {
                        servo_health.file_descriptor = fd;
                        servo_health.consecutive_errors = 0;
                        servo_health.needs_reset = false;
                        servo_health.last_reset = std::chrono::steady_clock::now();
                        file = fd; // Update global file descriptor
                        std::cout << "Servo controller reset successfully!" << std::endl;
                        return true;
                    }
                }
            }
        }
        close(fd);
    }
    
    std::cout << "Failed to reset servo controller" << std::endl;
    return false;
}
 
// Function to check and handle sensor errors
template<typename T>
bool handle_sensor_error(T& health, std::function<bool()> reset_function)
{
    health.consecutive_errors++;
    
    if (health.consecutive_errors >= MAX_CONSECUTIVE_ERRORS)
    {
        auto now = std::chrono::steady_clock::now();
        auto time_since_reset = std::chrono::duration_cast<std::chrono::milliseconds>(now - health.last_reset).count();
        
        if (time_since_reset >= RESET_TIMEOUT_MS)
        {
            health.needs_reset = true;
            if (reset_function())
            {
                return true;
            }
        }
    }
    return false;
}
 
// Function to mark sensor as healthy
template<typename T>
void mark_sensor_healthy(T& health)
{
    health.consecutive_errors = 0;
    health.last_success = std::chrono::steady_clock::now();
    health.needs_reset = false;
}
 
uint16_t read_distance(int file)
{
    uint8_t high_byte, low_byte;
    
    if (!read_register_safe(file, 0x1E, high_byte) || !read_register_safe(file, 0x1F, low_byte))
    {
        return 0; // Indicate error
    }
 
    uint16_t distance = (high_byte << 8) | low_byte;
 
    if (distance == 20 || distance > 8190)
    {
        return 8190;
    }
 
    return distance;
}
 
uint16_t read_distance_with_recovery(int sensor_id, int gpio_pin, uint8_t address)
{
    int file = vl53l0x_health[sensor_id].file_descriptor;
    
    if (file < 0 || !is_sensor_responsive(file))
    {
        // Try to reset sensor
        handle_sensor_error(vl53l0x_health[sensor_id], [sensor_id, gpio_pin, address]() {
            return reset_vl53l0x_sensor(sensor_id, gpio_pin, address);
        });
        
        file = vl53l0x_health[sensor_id].file_descriptor;
        if (file < 0)
        {
            return 8190; // Return max range on error
        }
    }
    
    // Try to start measurement
    if (!write_register_safe(file, 0x00, 0x01))
    {
        handle_sensor_error(vl53l0x_health[sensor_id], [sensor_id, gpio_pin, address]() {
            return reset_vl53l0x_sensor(sensor_id, gpio_pin, address);
        });
        return 8190;
    }
    
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
    
    uint16_t distance = read_distance(file);
    
    if (distance == 0) // Read error
    {
        handle_sensor_error(vl53l0x_health[sensor_id], [sensor_id, gpio_pin, address]() {
            return reset_vl53l0x_sensor(sensor_id, gpio_pin, address);
        });
        return 8190;
    }
    
    mark_sensor_healthy(vl53l0x_health[sensor_id]);
    return distance;
}
 
bool is_sensor_ready(int file)
{
    uint8_t ready_status;
    if (!read_register_safe(file, 0x13, ready_status))
    {
        return false;
    }
    return (ready_status & 0x01);
}
 
void measure_distance(ros::Publisher &distance_pub)
{
    uint16_t distance1 = read_distance_with_recovery(0, SHT_LOX1, LOX1_ADDRESS);
    uint16_t distance2 = read_distance_with_recovery(1, SHT_LOX2, LOX2_ADDRESS);
    uint16_t distance3 = read_distance_with_recovery(2, SHT_LOX3, LOX3_ADDRESS);
    uint16_t distance4 = read_distance_with_recovery(3, SHT_LOX4, LOX4_ADDRESS);
 
    std_msgs::UInt16MultiArray msg;
    msg.data.clear();
    msg.data.push_back(distance1);
    msg.data.push_back(distance2);
    msg.data.push_back(distance3);
    msg.data.push_back(distance4);
    distance_pub.publish(msg);
}
 
void setMode(int fd, uint8_t mode)
{
    std::lock_guard<std::mutex> lock(i2c_mutex);
    if (!write_register_safe(fd, BNO055_OPR_MODE_ADDR, mode))
    {
        handle_sensor_error(bno055_health, []() {
            return reset_bno055_sensor();
        });
    }
}
 
bool readEulerAngles(int fd, int32_t &yaw, int32_t &roll, int32_t &pitch, float *f = nullptr)
{
    std::lock_guard<std::mutex> lock(i2c_mutex);
    
    if (fd < 0 || !is_sensor_responsive(fd, BNO055_EULER_H_ADDR))
    {
        handle_sensor_error(bno055_health, []() {
            return reset_bno055_sensor();
        });
        fd = bno055_health.file_descriptor;
        if (fd < 0) return false;
    }
    
    uint8_t reg[1] = {BNO055_EULER_H_ADDR};
    if (write(fd, reg, 1) != 1)
    {
        handle_sensor_error(bno055_health, []() {
            return reset_bno055_sensor();
        });
        return false;
    }
 
    uint8_t buffer[6];
    if (read(fd, buffer, 6) != 6)
    {
        handle_sensor_error(bno055_health, []() {
            return reset_bno055_sensor();
        });
        return false;
    }
    // ---- BARU: nilai float BERTANDA (int16), resolusi 1/16 derajat ----
    if (f)
    {
        f[0] = (int16_t)(buffer[0] | (buffer[1] << 8)) / 16.0f; // yaw
        f[1] = (int16_t)(buffer[2] | (buffer[3] << 8)) / 16.0f; // roll
        f[2] = (int16_t)(buffer[4] | (buffer[5] << 8)) / 16.0f; // pitch
    }
 
    yaw = static_cast<int32_t>((buffer[0] | (buffer[1] << 8)) / 16.0 + 0.5);
    roll = static_cast<int32_t>((buffer[2] | (buffer[3] << 8)) / 16.0 + 0.5);
    pitch = static_cast<int32_t>((buffer[4] | (buffer[5] << 8)) / 16.0 + 0.5);
 
    yaw = (yaw + 360) % 360;
    roll = (roll + 360) % 360;
    pitch = (pitch + 360) % 360;
    
    mark_sensor_healthy(bno055_health);
    return true;
}
 
void vl53l0x_loop(ros::Publisher &distance_pub)
{
    while (ros::ok())
    {
        measure_distance(distance_pub);
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
}
 
static float wrap180(float a)
{
    while (a > 180.0f) a -= 360.0f;
    while (a < -180.0f) a += 360.0f;
    return a;
}
 
void bno055_loop(ros::Publisher &euler_pub, ros::Publisher &euler_f_pub,
                 int32_t initial_yaw, int32_t initial_roll, int32_t initial_pitch,
                 float f0_roll, float f0_pitch, float f0_yaw)
{
    ros::Rate rate(50); // Rate SENDIRI, 50 Hz (dulu 10 Hz dan dibagi dua thread)
    while (ros::ok())
    {
        int32_t yaw, roll, pitch;
        float f[3];
        if (readEulerAngles(bno055_health.file_descriptor, yaw, roll, pitch, f))
        {
            // topik lama (tidak berubah)
            int32_t y = (yaw - initial_yaw + 360) % 360;
            int32_t r = (roll - initial_roll + 360) % 360;
            int32_t p = (pitch - initial_pitch + 360) % 360;
            std_msgs::Int32MultiArray euler_array;
            euler_array.data = {y, r, p};
            euler_pub.publish(euler_array);
 
            // topik baru: float bertanda, relatif posisi awal (rata)
            std_msgs::Float32MultiArray mf;
            mf.data.resize(3);
            mf.data[0] = wrap180(f[0] - f0_yaw);
            mf.data[1] = wrap180(f[1] - f0_roll);
            mf.data[2] = wrap180(f[2] - f0_pitch);
            euler_f_pub.publish(mf);
        }
        rate.sleep();
    }
}
 
void set_pwm_freq(int file, float freq) {
    uint8_t oldmode = 0x10;
    write_register(file, MODE1, oldmode);
    uint8_t prescale = static_cast<uint8_t>(std::round(25000000.0 / (4096.0 * freq)) - 1);
    write_register(file, PRESCALE, prescale);
    write_register(file, MODE1, 0x00);
    usleep(500);
    write_register(file, MODE1, 0xA1);
}
 
bool set_servo_pwm_safe(int file, uint8_t channel, uint16_t on, uint16_t off) {
    if (!write_register_safe(file, LED0_ON_L + 4 * channel, on & 0xFF) ||
        !write_register_safe(file, LED0_ON_L + 4 * channel + 1, on >> 8) ||
        !write_register_safe(file, LED0_ON_L + 4 * channel + 2, off & 0xFF) ||
        !write_register_safe(file, LED0_ON_L + 4 * channel + 3, off >> 8))
    {
        return false;
    }
    return true;
}
 
void set_servo_pwm(int file, uint8_t channel, uint16_t on, uint16_t off) {
    set_servo_pwm_safe(file, channel, on, off);
}
 
uint16_t map_angle_to_pwm(float angle) {
    float min_pulse = 180;
    float max_pulse = 630;
    return static_cast<uint16_t>((angle / 180.0) * (max_pulse - min_pulse) + min_pulse);
}
 
void servoCallback(const std_msgs::Float32::ConstPtr& msg, int servo_id) {
    float angle = msg->data;
    if (angle < 0 || angle > 180) {
        return;
    }
    
    int servo_file = servo_health.file_descriptor;
    if (servo_file < 0 || !is_sensor_responsive(servo_file, MODE1))
    {
        handle_sensor_error(servo_health, []() {
            return reset_servo_controller();
        });
        servo_file = servo_health.file_descriptor;
        if (servo_file < 0) return;
    }
    
    if (!set_servo_pwm_safe(servo_file, servo_id, 0, map_angle_to_pwm(angle)))
    {
        handle_sensor_error(servo_health, []() {
            return reset_servo_controller();
        });
    }
    else
    {
        mark_sensor_healthy(servo_health);
    }
}
bool verify_vl53l0x(int i)
{
    int fd = vl53l0x_health[i].file_descriptor;
    if (fd < 0) { printf("S%d: fd tidak valid\n", i + 1); return false; }
 
    uint8_t id = 0;
    bool id_ok = read_register_safe(fd, 0xC0, id);
 
    write_register_safe(fd, 0x00, 0x01);                       // mulai ukur
    std::this_thread::sleep_for(std::chrono::milliseconds(50)); // tunggu tetap
 
    uint8_t st13 = 0, rs = 0, h = 0, l = 0;
    read_register_safe(fd, 0x13, st13);
    read_register_safe(fd, 0x14, rs);
    read_register_safe(fd, 0x1E, h);
    read_register_safe(fd, 0x1F, l);
    write_register_safe(fd, 0x0B, 0x01);
 
    int raw = (h << 8) | l;
    printf("S%d: id_read=%d id=0x%02X reg13=0x%02X status=%d raw=%d\n",
           i + 1, id_ok, id, st13, (rs >> 3) & 0x0F, raw);
 
    return id_ok && id == 0xEE && raw != 0 && raw != 20 && raw < 8190;
}
 
 
 
void setup_sensors()
{
    GPIO::setmode(GPIO::BCM);
    // --- TAMBAHKAN DUA BARIS INI UNTUK SENSOR IR ---
    GPIO::setup(IR_PIN, GPIO::IN);
    GPIO::setup(IR_PIN_2, GPIO::IN);
    
    GPIO::setup(SHT_LOX1, GPIO::OUT, GPIO::LOW);
    GPIO::setup(SHT_LOX2, GPIO::OUT, GPIO::LOW);
    GPIO::setup(SHT_LOX3, GPIO::OUT, GPIO::LOW);
    GPIO::setup(SHT_LOX4, GPIO::OUT, GPIO::LOW);
 
    GPIO::output(SHT_LOX1, GPIO::LOW);
    GPIO::output(SHT_LOX2, GPIO::LOW);
    GPIO::output(SHT_LOX3, GPIO::LOW);
    GPIO::output(SHT_LOX4, GPIO::LOW);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
 
    GPIO::output(SHT_LOX1, GPIO::HIGH);
    GPIO::output(SHT_LOX2, GPIO::HIGH);
    GPIO::output(SHT_LOX3, GPIO::HIGH);
    GPIO::output(SHT_LOX4, GPIO::HIGH);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    const int pins[4]  = {SHT_LOX1, SHT_LOX2, SHT_LOX3, SHT_LOX4};
    const uint8_t adr[4] = {LOX1_ADDRESS, LOX2_ADDRESS, LOX3_ADDRESS, LOX4_ADDRESS};
    for (int i = 0; i < 4; i++)
    {
        bool ok = false;
        for (int attempt = 1; attempt <= 3 && !ok; attempt++)
        {
            reset_vl53l0x_sensor(i, pins[i], adr[i]);
            ok = verify_vl53l0x(i);
            if (!ok) printf("VL53L0X %d gagal verifikasi (percobaan %d)\n", i + 1, attempt);
        }
        if (!ok) printf("PERINGATAN: VL53L0X %d tetap gagal setelah 3 percobaan\n", i + 1);
    }
    // Initialize all VL53L0X sensors
    // reset_vl53l0x_sensor(0, SHT_LOX1, LOX1_ADDRESS);
    // reset_vl53l0x_sensor(1, SHT_LOX2, LOX2_ADDRESS);
    // reset_vl53l0x_sensor(2, SHT_LOX3, LOX3_ADDRESS);
    // reset_vl53l0x_sensor(3, SHT_LOX4, LOX4_ADDRESS);
}
// Tambahkan fungsi loop baru khusus untuk membaca IR Sensor agar tidak mengganggu timing VL53L0X
void ir_sensor_loop(ros::Publisher &ir_pub)
{
    while (ros::ok() && keep_running)
    {
        std_msgs::Int32MultiArray ir_array;
        ir_array.data.clear();
 
        // Ambil data dari kedua sensor (0 = Terdeteksi, 1 = Aman)
        int ir1_val = GPIO::input(IR_PIN);
        int ir2_val = GPIO::input(IR_PIN_2);
 
        ir_array.data.push_back(ir1_val); // Index [0] -> Sensor IR 1
        ir_array.data.push_back(ir2_val); // Index [1] -> Sensor IR 2
 
        ir_pub.publish(ir_array);
 
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }
}
void foot_force_loop(FootRunner &runner)
{
    runner.loop(&keep_running);
}
int main(int argc, char **argv)
{
    ros::init(argc, argv, "sensor_node");
    ros::NodeHandle nh;
 
    ros::Publisher distance_pub = nh.advertise<std_msgs::UInt16MultiArray>("sensor_distance", 10);
    ros::Publisher euler_pub    = nh.advertise<std_msgs::Int32MultiArray>("imu/euler", 10);
    ros::Publisher euler_f_pub  = nh.advertise<std_msgs::Float32MultiArray>("imu/euler_f", 1);
    // Tambahkan publisher untuk Sensor IR
    ros::Publisher ir_pub = nh.advertise<std_msgs::Int32MultiArray>("sensor_ir", 10);
    ros::Subscriber servo1_sub = nh.subscribe<std_msgs::Float32>("servo1", 10, boost::bind(servoCallback, _1, 0));
    ros::Subscriber servo2_sub = nh.subscribe<std_msgs::Float32>("servo2", 10, boost::bind(servoCallback, _1, 3));
    ros::Subscriber servo3_sub = nh.subscribe<std_msgs::Float32>("servo3", 10, boost::bind(servoCallback, _1, 2));
    FootRunner foot_runner(nh);   // menerbitkan /foot_force (V) dan /foot_state (F, kontak); subscribe /foot_tare, /leg_phase
    // Initialize BNO055
    if (!reset_bno055_sensor())
    {
        std::cerr << "Failed to initialize BNO055 sensor." << std::endl;
        return -1;
    }
 
    // Initialize servo controller
    if (!reset_servo_controller())
    {
        std::cerr << "Failed to initialize servo controller." << std::endl;
        return -1;
    }
 
    // Setup VL53L0X sensors
    setup_sensors();
 
    // ... ganti pembacaan orientasi awal:
    int32_t initial_yaw, initial_roll, initial_pitch;
    float f0[3] = {0, 0, 0};
    if (!readEulerAngles(bno055_health.file_descriptor, initial_yaw, initial_roll, initial_pitch, f0))
    {
        std::cerr << "Failed to read initial orientation." << std::endl;
        return -1;
    }
 
    ros::Rate loop_rate(10);
 
    std::thread vl53l0x_thread(vl53l0x_loop, std::ref(distance_pub));
    // ... ganti pembuatan thread bno:
    std::thread bno055_thread(bno055_loop, std::ref(euler_pub), std::ref(euler_f_pub),
                          initial_yaw, initial_roll, initial_pitch,
                          f0[1], f0[2], f0[0]);
    std::thread ir_thread(ir_sensor_loop, std::ref(ir_pub));
    std::thread foot_thread(foot_force_loop, std::ref(foot_runner));
    while (ros::ok() && keep_running)
    {
        ros::spinOnce();
        loop_rate.sleep();
    }
 
    keep_running = false;
    vl53l0x_thread.join();
    bno055_thread.join();
    ir_thread.join();foot_thread.join();
    // Close all file descriptors
    if (bno055_health.file_descriptor >= 0) close(bno055_health.file_descriptor);
    if (servo_health.file_descriptor >= 0) close(servo_health.file_descriptor);
    for (int i = 0; i < 4; i++) {
        if (vl53l0x_health[i].file_descriptor >= 0) close(vl53l0x_health[i].file_descriptor);
    }
 
    GPIO::cleanup();
    return 0;
}