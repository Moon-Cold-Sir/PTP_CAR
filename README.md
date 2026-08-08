CameraWebServer_usable_ESPWIFI
This folder contains the firmware implementation for the ESP32 platform, integrating the onboard OV2640 camera module. The system supports Wi-Fi–based real‑time image transmission. Upon startup, the device prints its assigned IP address to the serial monitor, which can then be accessed via any standard web browser to enable a wireless video streaming interface.

StepperMotor_PID
This module implements a closed‑loop, position‑mode PID controller for a stepper motor. The primary objective is to rapidly adjust the tilt angle of a track so that a rolling ball remains balanced at a designated setpoint. The core control logic resides within the process_data() function. While the current implementation is functional, it was developed under time constraints and offers considerable room for optimisation—particularly in terms of parameter tuning, response smoothing, and disturbance rejection.

ra_Car
This directory contains code for a line‑tracking vehicle. Due to schedule limitations, the implementation is preliminary and not intended for production use. It is provided for reference only, and direct reuse or adaptation is not recommended without substantial revision.

📁 yolo_tracking_uart
This codebase is specifically designed for the K230 platform to perform object detection and tracking using the YOLO algorithm. The implementation is currently at an early stage; it includes comprehensive in‑line comments, making it suitable for internal study and further development. Significant enhancements are expected in future iterations
