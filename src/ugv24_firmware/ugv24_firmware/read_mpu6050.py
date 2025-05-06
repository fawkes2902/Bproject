#!/usr/bin/env python3
import rclpy.time
import smbus
import rclpy
from rclpy.node import Node
# from rclpy.qos import qos_profile_sensor_data
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu

PWR_MGMT_1   = 0x6B
SMPLRT_DIV   = 0x19
CONFIG       = 0x1A
GYRO_CONFIG  = 0x1B
INT_ENABLE   = 0x38
ACCEL_XOUT_H = 0x3B
ACCEL_YOUT_H = 0x3D
ACCEL_ZOUT_H = 0x3F
GYRO_XOUT_H  = 0x43
GYRO_YOUT_H  = 0x45
GYRO_ZOUT_H  = 0x47
DEVICE_ADDRESS = 0x68

qos_profile_data = QoSProfile(
    depth=10,
    reliability=ReliabilityPolicy.RELIABLE
)

class MPU6050_Driver(Node):

    def __init__(self):
        super().__init__("read_mpu6050")
        
        # I2C Interafce
        self.is_connected_ = False
        self.init_i2c()

        # ROS 2 Interface
        self.imu_pub_ = self.create_publisher(Imu, "/imu/raw_data", qos_profile=qos_profile_data)     # qos_profile=qos_profile_sensor_data
        self.imu_msg_ = Imu()
        self.imu_msg_.header.frame_id = "base_footprint"
        self.frequency_ = 0.01
        self.timer_ = self.create_timer(self.frequency_, self.timerCallback)

        # Offset values
        self.acc_x_offset = -1999
        self.acc_y_offset = -4847
        self.acc_z_offset = 1769
        self.gyro_x_offset = 68
        self.gyro_y_offset = -10
        self.gyro_z_offset = 135

    def timerCallback(self):
        try:
            if not self.is_connected_:
                self.init_i2c()
            
            # Read Accelerometer raw value
            acc_x = self.read_raw_data(ACCEL_XOUT_H) - self.acc_x_offset
            acc_y = self.read_raw_data(ACCEL_YOUT_H) - self.acc_y_offset
            acc_z = self.read_raw_data(ACCEL_ZOUT_H) - self.acc_z_offset
            
            # Read Gyroscope raw value
            gyro_x = self.read_raw_data(GYRO_XOUT_H) - self.gyro_x_offset
            gyro_y = self.read_raw_data(GYRO_YOUT_H) - self.gyro_y_offset
            gyro_z = self.read_raw_data(GYRO_ZOUT_H) - self.gyro_z_offset
            
            # Full scale range +/- 250 degree/C as per sensitivity scale factor     
            self.imu_msg_.linear_acceleration.x = -1 * acc_x / 1670.13 + 1.383
            self.imu_msg_.linear_acceleration.y = -1 * acc_y / 1670.13 + 2.904
            self.imu_msg_.linear_acceleration.z = -1 * acc_z / 1670.13 - 0.449
            self.imu_msg_.angular_velocity.x = gyro_x  * 0.000133
            self.imu_msg_.angular_velocity.y = gyro_y  * 0.000133
            self.imu_msg_.angular_velocity.z = -1 * gyro_z  * 0.000133

            self.imu_msg_.header.stamp = self.get_clock().now().to_msg()
            self.imu_pub_.publish(self.imu_msg_)
        except OSError:
            self.is_connected_ = False

    def init_i2c(self):
        try:
            self.bus_ = smbus.SMBus(1)
            self.bus_.write_byte_data(DEVICE_ADDRESS, SMPLRT_DIV, 7)
            self.bus_.write_byte_data(DEVICE_ADDRESS, PWR_MGMT_1, 1)
            self.bus_.write_byte_data(DEVICE_ADDRESS, CONFIG, 0)
            self.bus_.write_byte_data(DEVICE_ADDRESS, GYRO_CONFIG, 0)
            self.bus_.write_byte_data(DEVICE_ADDRESS, INT_ENABLE, 1)
            self.is_connected_ = True
        except OSError:
            self.is_connected_ = False
        
    def read_raw_data(self, addr):
        #Accelero and Gyro value are 16-bit
        high = self.bus_.read_byte_data(DEVICE_ADDRESS, addr)
        low = self.bus_.read_byte_data(DEVICE_ADDRESS, addr+1)
        
        #concatenate higher and lower value
        value = ((high << 8) | low)
            
        #to get signed value from mpu6050
        if(value > 32768):
            value = value - 65536
        return value


def main():
    rclpy.init()
    mpu6050_driver = MPU6050_Driver()
    rclpy.spin(mpu6050_driver)
    mpu6050_driver.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
