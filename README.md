# esp32-where-i-am
ESP32-CAM board with the NEO-6M GPS antena integrated.

- 
- Sample of the collected data on the serial output and the Python script for post processesing is provided as well. 
This script serves to demonstrate the practical benefit of Kalman filter (smoother tracking), as well as residual analysis.

- How to launch this code for just reading the output data on serial output from Ardruino:
1) Import mainCode.ino file to Ardruino IDE and upload code to the ESP32-CAM.
2) Assemble the circuit according to schematics and verify functionality, double chekc baud rate of your sensors.

- Demo of the functionality: see attached screenshot from the server

- Limitations on the hardware: 
This script was functional on Arduino UNO and ESP32-CAM boards, therefore any hardware can run this project.


- Future implementations: 
1) Implement Kalman filter to smooth the GPS readings. 

Lessons learned:
1) Always verify which baud rate your sensor has, use simplier setups for that.
2) Always check all cables integrity, verify that USB cables actually send data.
3) Tx is connected to Rx on another side, not to Tx as well.
