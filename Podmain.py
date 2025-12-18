##### IMPORTS #####

from machine import Pin, ADC, I2C
from ToFLib import VL53L0X
from IMU3 import MMA8451
from time import sleep
from onewire import DS18X20, OneWire
import network
import espnow
import time
import struct
import uasyncio as asyncio
import ujson



##### PINS #####

temp = DS18X20(OneWire(Pin(4))) #Temperature Sensor
xshut1 = Pin(18, Pin.OUT, value=0) #ToF XSHUTs
xshut2 = Pin(16, Pin.OUT, value=0)
xshut3 = Pin(0, Pin.OUT, value=0)
xshut4 = Pin(19, Pin.OUT, value=0)
xshut5 = Pin(17, Pin.OUT, value=0)
xshut6 = Pin(2, Pin.OUT, value=0)
adc1 = ADC(Pin(32)) #Light Sensor 1
adc2 = ADC(Pin(33)) #Light Sensor 2
adc3 = ADC(Pin(35)) #Light Sensor 3
adc4 = ADC(Pin(34)) #Battery Voltage
i2c = I2C(1, scl=Pin(22), sda=Pin(21), freq=100000)



##### VARIABLES #####

### Obstacle Detection ###
obstacleright, obstacleleft = 1000, 1000 #Closest distance value on either side 
distances = [1000,1000,1000,1000,1000,1000] #distance values for all 6 ToFs in cm
ToFs = {"Sensors": [],
        "XSHUTs": [xshut1, xshut2, xshut3, xshut4 ,xshut5, xshut6],
        "Addresses": [0x31,0x32,0x33,0x34,0x35,0x36],
        "Biases": [(-0.0129 , 0.2745 , 3.41625),(-0.0003 , 0.07725 , 6.16688),(-0.02145 , 0.39725 , 1.04188),(-0.01723 , 0.29925 , 3.24625),(-0.00215 , 0.15575 , 2.60437),(-0.00342, 0.45982, 3.20394)]}

### Motion Tracking ###
#Threshold brightnesses to differentiate between black and white stripes:
with open("CalibValues.json", "r") as f:
    calib_values = ujson.load(f)
threshold_1_black, threshold_1_white, threshold_2_black, threshold_2_white, threshold_3 = calib_values[0][1], calib_values[0][2], calib_values[1][0], calib_values[1][0], calib_values[2][0] 
#binary position codes when direction is right
codesright = ['00000001000', '00000010000', '00000100000', '00001000001', '00010000010', '00100000101', '01000001010', '10000010100', '00000101000', '00001010001', '00010100011','00101000110', '01010001100', '10100011000', '01000110000', '10001100001', '00011000011', '00110000111', '01100001110', '11000011100', '10000111001', '00001110010', '00011100100', '00111001000', '01110010000', '11100100000', '11001000001', '10010000010', '00100000100', '01000001001', '10000010010', '00000100100', '00001001001', '00010010010', '00100100101', '01001001010', '10010010100', '00100101000', '01001010001', '10010100010', '00101000101', '01010001011', '10100010110', '01000101100', '10001011001', '00010110011', '00101100110', '01011001100', '10110011000', '01100110000', '11001100001', '10011000011', '00110000110', '01100001101', '11000011010', '10000110100', '00001101001', '00011010011', '00110100111', '01101001110', '11010011100', '10100111000', '01001110001', '10011100011', '00111000111', '01110001111', '11100011110', '11000111101', '10001111010', '00011110100', '00111101000', '01111010000', '11110100000', '11101000001', '11010000010', '10100000100', '01000001000', '10000010001', '00000100010', '00001000101', '00010001010', '00100010100', '01000101001', '10001010010', '00010100100', '00101001001', '01010010010', '10100100100', '01001001001', '10010010011', '00100100110', '01001001101', '10010011010', '00100110101', '01001101010', '10011010100', '00110101000', '01101010001', '11010100010', '10101000101', '01010001010', '10100010101', '01000101010', '10001010101', '00010101010', '00101010101', '01010101011', '10101010110', '01010101100', '10101011001', '01010110010', '10101100101', '01011001011', '10110010111', '01100101110', '11001011101', '10010111011', '00101110110', '01011101100', '10111011000', '01110110000', '11101100001', '11011000011', '10110000110', '01100001100', '11000011001', '10000110010', '00001100101', '00011001011', '00110010110', '01100101101', '11001011010', '10010110100', '00101101001', '01011010011', '10110100110', '01101001101', '11010011011', '10100110110', '01001101101', '10011011011', '00110110111', '01101101110', '11011011100', '10110111000', '01101110001', '11011100011', '10111000111', '01110001110', '11100011101', '11000111010', '10001110101', '00011101011', '00111010111', '01110101111', '11101011110', '11010111100', '10101111001', '01011110011', '10111100111', '01111001111', '11110011111', '11100111111', '11001111110', '10011111100', '00111111000', '01111110000', '11111100000', '11111000001', '11110000010', '11100000100', '11000001000', '10000010000', '00000100001']
#flipped binary position codes when direction is left
codesleft = ['01100010100', '00110001010', '00011000101', '00001100010', '10000110001', '11000011000', '11100001100', '01110000110', '00111000011', '10011100001', '01001110000', '00100111000', '00010011100', '00001001110', '00000100111', '10000010011', '01000001001', '00100000100', '10010000010', '01001000001', '00100100000', '10010010000', '01001001000', '10100100100', '01010010010', '00101001001', '00010100100', '10001010010', '01000101001', '10100010100', '11010001010', '01101000101', '00110100010', '10011010001', '11001101000', '01100110100', '00110011010', '00011001101', '00001100110', '10000110011', '11000011001', '01100001100', '10110000110', '01011000011', '00101100001', '10010110000', '11001011000', '11100101100', '01110010110', '00111001011', '00011100101', '10001110010', '11000111001', '11100011100', '11110001110', '01111000111', '10111100011', '01011110001', '00101111000', '00010111100', '00001011110', '00000101111', '10000010111', '01000001011', '00100000101', '00010000010', '10001000001', '01000100000', '10100010000', '01010001000', '00101000100', '10010100010', '01001010001', '00100101000', '10010010100', '01001001010', '00100100101', '10010010010', '11001001001', '01100100100', '10110010010', '01011001001', '10101100100', '01010110010', '00101011001', '00010101100', '10001010110', '01000101011', '10100010101', '01010001010', '10101000101', '01010100010', '10101010001', '01010101000', '10101010100', '11010101010', '01101010101', '00110101010', '10011010101', '01001101010', '10100110101', '11010011010', '11101001101', '01110100110', '10111010011', '11011101001', '01101110100', '00110111010', '00011011101', '00001101110', '10000110111', '11000011011', '01100001101', '00110000110', '10011000011', '01001100001', '10100110000', '11010011000', '01101001100', '10110100110', '01011010011', '00101101001', '10010110100', '11001011010', '01100101101', '10110010110', '11011001011', '01101100101', '10110110010', '11011011001', '11101101100', '01110110110', '00111011011', '00011101101', '10001110110', '11000111011', '11100011101', '01110001110', '10111000111', '01011100011', '10101110001', '11010111000', '11101011100', '11110101110', '01111010111', '00111101011', '10011110101', '11001111010', '11100111101', '11110011110', '11111001111', '11111100111', '01111110011', '00111111001', '00011111100', '00001111110', '00000111111', '10000011111', '01000001111', '00100000111', '00010000011', '00001000001', '10000100000']
code = "" #Current position code
codeposition = 0 #Position as determined by code
color1, color2 = 1, 0 #Color flags for Light Sensors 1 and 2 
direction = 1 #1 = right, 2 = left, 0 = none
position = 5 #Counted position
velocity = 0
velocities = [] #last 3 velocity values to determine average for smoother displaying
veltime = time.ticks_ms() #time between two stripe crossings to measure velocity

### Comms ###
#ESPNow functional variables:
e = None 
slave_track = None
slave_gui = None
received_msg = None
#ESPNow Message-IDs:
FREQUENT_FROM_POD       = 0x01  
INFREQUENT_FROM_POD     = 0x02  
FROM_TRACK              = 0x03
PING_FROM_GUI           = 0x04
DIRECTION_FROM_GUI      = 0x05
POSITION_SET            = 0x06
DIRTOPOD                = 0x07
POSITION_FROM_GUI       = 0x08
CALIBRATION_STATUS      = 0x09
ESPNOW_HB_TRACK_TO_GUI  = 0x0A
ssid = "WLun" #Wifi SSID
password = "WLun_123" #Wifi password

### Others ###
height = 2 #Height of pod above track in cm
temp_pod = 20 #Pod onboard temperature
battery_voltage = 5 #Battery voltage in V



##### HARDWARE FUNCTIONS #####

def ToF_Init(amount):
    for i in range(amount):
        ToFs.get("XSHUTs")[i].on()
        sleep(0.1)
        try:
            ToFs["Sensors"].append(VL53L0X(i2c,0x29))
            ToFs.get("Sensors")[i]._register(0x8A, ToFs.get("Addresses")[i])  
            ToFs.get("Sensors")[i].address = ToFs.get("Addresses")[i]
            print("ToF", i+1, "Init Successful")
        except:
            print("ToF", i+1, "Init Fail")


async def read_tofs(): 
    global obstacleright, obstacleleft, distances
    while True:
        try:
            #Direction right: ToFs 0-2, Direction Left: ToFs 3-5
            Range = 0 if direction == 1 or direction == 0 else 3 #Variable to determine which Sensors are read
            for i in range(Range,len(ToFs.get("Sensors"))):
                distance = ToFs.get("Sensors")[i].ping()/10
                bias1, bias2, bias3 = ToFs.get("Biases")[i]
                distance = round(distance-(bias1*distance**2+bias2*distance+bias3),1) #Correction of the measured values according to sensor bias
                await asyncio.sleep_ms(10) #During asyncio.sleep, other tasks are performed
                distances[i] = distance if distance <= 216 else 1000 #default to 1000 if measured value is longer than the track
                if direction == 1 and i == 2: break
            if direction == 1:
                distances[3], distances[4], distances[5] = 1000, 1000, 1000
            if direction == 2:
                distances[0], distances[1], distances[2] = 1000, 1000, 1000
            obstacleright = min(distances[:3]) #Determine minimum value for frequent sending
            obstacleleft = min(distances[3:])
        except:
            print("Read fail")


def velocity_detection():
    global velocity, veltime, velocities
    if time.ticks_diff(time.ticks_ms(), veltime) != 0:
        velocities.append(0.6 / (time.ticks_diff(time.ticks_ms(), veltime)/1000))
    velocity = round(sum(velocities)/len(velocities),1) #Determine current average velocity for smoother displaying
    if len(velocities) > 3: velocities = velocities[1:]
    veltime = time.ticks_ms()


async def position_detection():
    global position, direction, color1, color2, velocity
    #color: 0 = White, 1 = Black
    #direction: 1 = Right, 2 = Left, 0 = None
    while True:
        brightness1 = round(adc1.read_u16() * 3.3 / 65535, 2)
        brightness2 = round(adc2.read_u16() * 3.3 / 65535, 2)
        #Threshold white = 66% of brightness span, threshold black = 33% of brightness span
        if brightness1 > threshold_1_white and color1 == 1: #Light sensor 1 detection of white stripes
            position = position+1 if color2 == 1 else position-1 #Count position according to actual direction
            if direction == 1:
                if color2 == 1: read_codes()
            elif direction == 2:
                if color2 == 0: read_codes()
            color1 = 0
            velocity_detection()
        if brightness1 < threshold_1_black and color1 == 0: #Light sensor 1 detection of black stripes
            position = position+1 if color2 == 0 else position-1
            if direction == 1:
                if color2 == 0: read_codes()
            elif direction == 2:
                if color2 == 1: read_codes()
            color1 = 1
            velocity_detection()
        if brightness2 > threshold_2_white and color2 == 1: #Light sensor 2 detection of white stripes
            color2 = 0
            velocity_detection() #Calculate velocity when stripe crossing occurs
        if brightness2 < threshold_2_black and color2 == 0: #Light sensor 2 detection of black stripes
            color2 = 1
            velocity_detection()
        if time.ticks_diff(time.ticks_ms(), veltime)/1000 > 3: #When no stripe crossing occurs for 3s, set velocity to 0
            velocity = 0
        await asyncio.sleep_ms(10) #During asyncio.sleep, other tasks are performed


def read_codes():
    global code, position, codeposition, direction
    #position = counted position, codeposition = position determined by code
    codeposition=0
    brightness3 = round(adc3.read_u16() * 3.3 / 65535, 2)
    #Threshold 3 = 50% of brightness span
    code += "0" if brightness3 > threshold_3 else "1" if brightness3 < threshold_3 else "" #Detecting code
    codes = codesright if direction == 1 else codesleft #Choose lookup table according to direction
    if code in codes and len(code) == 11:
        codeposition=codes.index(code)
        if codes.index(code) != position and abs(codeposition-position) < 5: #Adjust position if necessary
            print("Adjustment:")
            position = codes.index(code)
    if len(code) == 11: #Remove oldest digit
        code = code[1:]

       
def lightsensor_calibration(): #Determination of thresholds to differentiate between black and white stripes
    global threshold_1_black, threshold_1_white, threshold_2_black, threshold_2_white, threshold_3
    LS_data, avg_white, avg_black, calib_values = [[],[],[]], [[],[],[]], [[],[],[]], [[],[],[]]
    LS = [adc1, adc2, adc3]
    print("Go")
    sleep(0.5)
    for i in range(250): #Measure brightness values while slowly moving pod over track for 5s
        for j in range(3):
            LS_data[j].append(round(LS[j].read_u16() * 3.3 / 65535,2))
        sleep(0.02)
    for j in range(3): #Calculate average mean, min and max values
        for i in range(1,250):
            if round(LS_data[j][i]/LS_data[j][i-1],2) <= 1.03 and round(LS_data[j][i]/LS_data[j][i-1],2) >= 0.97 :
                if LS_data[j][i] < (max(LS_data[j])+min(LS_data[j]))/2:
                    avg_black[j].append(LS_data[j][i])
                else:
                    avg_white[j].append(LS_data[j][i])
        calib_values[j].append(round((sum(avg_black[j])/len(avg_black[j])+sum(avg_white[j])/len(avg_white[j]))/2,2)) #50% of brightness span
        calib_values[j].append(round(sum(avg_black[j])/len(avg_black[j])+(sum(avg_white[j])/len(avg_white[j])-sum(avg_black[j])/len(avg_black[j]))/3,2)) #33% of brightness span
        calib_values[j].append(round(sum(avg_black[j])/len(avg_black[j])+2*(sum(avg_white[j])/len(avg_white[j])-sum(avg_black[j])/len(avg_black[j]))/3,2)) #66% of brightness span
        print(calib_values[j])
    threshold_1_black, threshold_1_white, threshold_2_black, threshold_2_white, threshold_3 = calib_values[0][1], calib_values[0][2], calib_values[1][1], calib_values[1][2], calib_values[2][0]
    with open("CalibValues.json", "w") as f:
        ujson.dump(calib_values, f)
        

async def read_temperature():
    global temp_pod
    while True:
        temp.start_conversion()         
        await asyncio.sleep_ms(750) #During asyncio.sleep, other tasks are performed
        temp_pod = round(temp.read_temp_async(),1)
    await asyncio.sleep_ms(250)



##### COMMS FUNCTIONS #####
    
def espnow_callback(e):
    global received_msg
    peer, msg = e.recv(0)
    if peer:
        received_msg = (peer, msg)
        

async def handle_espnow_messages(): #Processing of incoming messages
    global received_msg, position, direction, calibrate, veltime
    while True:
        try:
            if received_msg:
                peer, msg = received_msg
                received_msg = None     
                if msg is not None and len(msg) > 0:
                    msg_id = msg[0]
                    if msg_id == POSITION_SET or msg_id == POSITION_FROM_GUI: #Setting position received from GUI
                        try:
                            position = struct.unpack('f', msg[1:])[0]
                            print("Received position:", position)
                        except:
                            print("Message unpacking fail")
                    elif msg_id == DIRTOPOD: #Setting direction received from GUI
                        try:
                            direction = struct.unpack('B', msg[1:])[0]
                            print("Received direction:", direction)
                            veltime = time.ticks_ms()
                        except:
                            print("Message unpacking fail")                                    
                    elif msg_id == ESPNOW_HB_TRACK_TO_GUI: #Connection checking
                        try:
                            HB = struct.unpack('B', msg[1:])[0]
                            print("Received heartbeat")
                        except:
                            print("Message unpacking fail")
                    elif msg_id == CALIBRATION_STATUS: #Light Sensor Calibration Order received from GUI
                        try:
                            calibrate = struct.unpack('B', msg[1:])[0]
                            print("Received calibration command")
                            lightsensor_calibration()
                            calibrate = 0
                        except:
                            print("Message unpacking fail")
        except:
            print("Message reception fail")
        await asyncio.sleep_ms(10)
       

async def send_infrequent_data(interval_s): #Sending Housekeeping Data every 0.5 s
    global e, slave_gui, INFREQUENT_FROM_POD, temp_pod, distances
    while True:
        battery_voltage = round(adc4.read() * 1.3 / 511 * 5, 1)
        data_infrequent = struct.pack('<ffffffff', distances[0],distances[1],distances[2],distances[3],distances[4],distances[5], temp_pod, battery_voltage)
        msg_infrequent = struct.pack('B', INFREQUENT_FROM_POD) + data_infrequent
        try:
            e.send(slave_gui, msg_infrequent)
        except:
            print("Sending Fail")
        await asyncio.sleep(interval_s) 
        
        
async def send_frequent_data(interval_s): #Sending motion data every 40 ms
    global e, slave_track, slave_gui, FREQUENT_FROM_POD, position, velocity, obstacleright, obstacleleft, height
    while True:
        data_frequent = struct.pack('<fffff', position, velocity, obstacleright, height, obstacleleft)
        msg_frequent = struct.pack('B', FREQUENT_FROM_POD) + data_frequent      
        try:
            e.send(slave_track, msg_frequent)
            e.send(slave_gui, msg_frequent)
        except:
            print("Sending Fail")
        await asyncio.sleep(interval_s) 

      
def Wifi_Conn():
    global ssid, password
    sta = network.WLAN(network.STA_IF)
    sta.active(True)
    sta.connect(ssid, password)
    while not sta.isconnected():
        print("Connecting...")
        sleep(0.5)


def ESPNow_Conn(): #Setup of ESPNow comms protocol
    global e, slave_track, slave_gui
    e = espnow.ESPNow()
    e.active(True)
    print(network.WLAN().config('mac'))
    slave_track = b'\x00\x4b\x12\x99\xf2\xa8'
    e.add_peer(slave_track)
    slave_gui = b'\x94\xE6\x86\x09\x82\xB4'
    e.add_peer(slave_gui) 
    e.irq(espnow_callback)



##### MAIN #####
    
### Setup ###
Wifi_Conn()
ESPNow_Conn()
ToF_Init(6)

### Loop ###
loop = asyncio.get_event_loop()

loop.create_task(read_tofs())
loop.create_task(position_detection())
loop.create_task(read_temperature())
loop.create_task(send_frequent_data(0.04)) 
loop.create_task(send_infrequent_data(0.5))  
loop.create_task(handle_espnow_messages())

loop.run_forever()     