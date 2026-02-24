# watertank-simulator.py and watertank-controller.py

This is a simple simulation of a watertank that can be controlled over modbus/TCP in the same way as a real modbus device. The watertank model implements:
- input and output valves
- water level readout
- high and low water level sensors
- simple graphical display that reflect the model's state variables
- a modbus/TCP server/slave that can be controlled via a modbus/TCP client/master. The watertank-controller.py script is the matching client that controls the device.

The simulator maintains its own state (water level, net flow, valve state, etc), based on whether the input or output valves are open/closed. On startup, the tank is 50% full and both valves are closed, so nothing will happen until a modbus client/master connects to it.

## Purpose
The purpose of this code is to make it easy to add a semi-realistic (although admittedly very simplistic) industrial process control application to virtualized environments, like VMs running on Titanium for demo and experimening purposes. 

The code is written entirely in python 2.7 and other than a few python libraries (pymodbus and pygame) shouldn't have many other dependencies.

The idea is to run the controller in a small virtual machine on TiC and run the simulator as a stand-in for a real physical device. The watertank simulator could either run on another VM on TiC, or externally on a laptop or Raspberry Pi to demonstrate a virtual controller controlling a "physical" device.

## ISA-95/Perdue Model levels
The watertank simulator represents a level 0 device in terms of the ISA-95/Perdue model -- in other words, a physical device with network control capability. 

The watertank-controller represents a level 1 device. It would be easy to tie this into higher levels of the Perdue stack by adding and agent from some type of supervisory system. (HDC for example!)

## Installation
Make sure you have python 2.7 installed and if pymodbus and pygame aren't already installed, add them with pip, apt, etc:
```
pip install pymodbus
pip install pygame
```
or on Ubuntu Linux:

```
sudo apt install python-pymodbus
sudo apt install python-pygame
```

## Running
Run the simulator first:

```
python watertank-simulator.py
```
![watertank-display](media/watertank.png)

If a 640x480 windows appear with the watertank, go ahead and run the controller
```
python watertank-controller.py
```

If all is working, the tank should start cycling between filling and draining. If the controller is killed, the tank will continue whatever it was doing until the tank is full or empty.

The green high-water and low-water "indicators" will normally be green, but will turn red when the water level goes above or below the respective sensor, like this:

![simulator-running](media/watertank2.png)

## Cleanup
Note that the watertank-simulator spawns a couple of threads and doesn't clean up after itself, so you probably have to do a 'ps aux | grep watertanks-simulator.py' (or equivalent on your platform) to kill the leftover process.

If you start the simulator and get an error like 'port 5020 already in  use', you probably have an old process still hanging on to it.

## Running the controller remotely 
The watertank-controller script can run on the same machine (using localhost, port 5020 which it does by default) but can also be run on different machine. Just edit the script and change 'localhost' to the IP address of the machine running the simulator/server.

## Injecting problems
For demos, you can simulate faults by playing with the update period, which could cause the tank to max out, or completely drain. 

You could also play with the inflow and outflow rates in the WatertankState class in the watertank-simulator.py script.


Rich Moore
richard.moore@windriver.com
