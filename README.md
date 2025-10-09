# esp32-where-i-am
ESP32-CAM board with the NEO-6M GPS antena integrated. Kalman filter serves to smooth the data, as the antena noise itself is quite substantial even in still mode.
Fully autonomous system that does not require wired connection and Internet. Once the ESP32 connects to a wifi it is possible to monitor the GPS data offline by locally assigned IP.
![demo assembly](https://github.com/DmaslovDataProg/esp32-where-i-am/blob/main/demoAssembly.jpg)

## How to launch this code for just reading the output data on serial output from Ardruino:
1) Import `mainCode.ino` file to Ardruino IDE and upload code to the ESP32-CAM. Insert your wifi credentials
2) Assemble the circuit according to schematics and verify functionality, double check baud rate of your sensors.
3) Wait until ESP32 connects to wifi, check on router page what is the IP.
4) In browser go to IP adress and see the server visualisation. 

## Demo of the functionality: 
See attached screenshot from the server and check the [video](https://youtu.be/9znHVxi-T94?si=sCg3_XgMwGk_IhMD) .

## Limitations on the hardware: 
This script is functional on Arduino UNO and ESP32-CAM boards, therefore any similar hardware can run this project.


## Future implementations: 
1) Add radar to the system to sense the distances. 
2) Add camera to provide the fusion with radar and measure distance to the object. 

## Lessons learned:
1) Always verify which baud rate your sensor has, use simplier setups for that.
2) Always check all cables integrity, verify that USB cables actually send data.
3) Tx is connected to Rx on another side, not to Tx as well.
