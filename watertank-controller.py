#!/usr/bin/env python
'''
watertank-controller.py

This controller uses pymodbus to talk to the watertank-simulator via modbus/TCP.
The controller implments a simple cycle that fills the tank until it reaches the high-water sensor and then drains the tank until it reaches the low-water sensor.

Playing with the period of the control loop can cause failures to ocur for demo purposes.

Dependencies: pymodbus

author: Rich Moore, richard.moore@windriver.com Sept 9, 2017
'''
from __future__ import print_function
from __future__ import division
from pymodbus.client.sync import ModbusUdpClient
from pymodbus.client.sync import ModbusTcpClient
import time
import logging

class TankState(object):
    def __init__(self):
        self.water_level_state = "WL_UNKNOWN"
        self.valve_state = "VS_UNKNOWN"
        self.sensor_state = "SS_UNKNOWN"
        self.operating_state = "OS_UNKNOWN"

water_level_state = {
    "WL_UNKNOWN" : "Water Level Unknown",
    "WL_MAX" : "Water Level Max/Full",
    "WL_HI_MARK" : "Water Level Hi Mark",
    "WL_IN_LIMITS": "Water Level within limits",
    "WL_LO_MARK" : "Water Level Lo Mark",
    "WL_MIN" : "Water Level Min/Empty"
}

valve_state = {
    "VS_UNKNOW" : "Valve State Unknown",
    "VS_ALL_CLOSED" : "Valve State All Closed",
    "VS_DRAINING" : "Valve State Draining",
    "VS_FILLING" : "Valve State Filling",
    "VS_ALL_OPEN" : "Valve State All Open"
}

sensor_state = {
    "SS_UNKOWN" : "Tank Sensor State Unknown",
    "SS_OK" : "Tank Sensor State OK",
    "SS_ERROR" : "Tank Sensor State Error"
}

operating_state = {
    "OS_UNKNOWN" : "Tank Operating State: Unknown",
    "OS_QUIET" : "Tank Operating State: Quiet - valves closed, Level within limits",
    "OS_FILLING" : "Tank Operating State: Filling, Level within limits",
    "OS_FILLING_HI" : "Tank Operating State: Filling, Level above HI Limit",
    "OS_FIllING_MAX" : "Tank Operating State: Filling, Level at MAX",
    "OS_DRAINING" : "Tank Operating State: Draining, Level within Limits",
    "OS_DRAINING_LO" : "Tank Operating State: Draining, Level below LO Limit",
    "OS_DRAINING_MIN" : "Tank Operating State: Draining, Level at Min"
}


'''
Define modbus functions for the water tank controller

Coils (discrete outputs):
co0 = inlet valve state. True = open (allows water to flow into tank) False=closed
co1 = outlet valve state True = open (water can leave the tank) False = closed

Discrete inputs:
di0 = low water sensor
di1 = 90% full sensor

input registers:
ireg0 = water level (0-1000)

holding registers:
not used

'''

def input_valve(client,operation):
    if operation == "close":
        client.write_coil(0,False, unit=1)
    elif operation == "open":
        client.write_coil(0,True, unit=1)
    elif operation == "read":
        return client.read_coil(0,unit=1)


def output_valve(client, operation):
    if operation == "close":
        client.write_coil(1, False, unit=1)
    elif operation == "open":
        client.write_coil(1, True, unit=1)
    elif operation == "read":
        return client.read_coil(1, unit=1)

def toggle_output_valve(client):
    rr = client.read_coils(0, 2, unit=1)
    if rr.bits[1] == True:
        client.write_coil(1, False, unit=1)
    else:
        client.write_coil(1, True, unit=1)
    rr=client.read_coils(0,2, unit=1)
    print("New value for input_valve=%d"%rr.bits[1])


def read_watertank(client):
    # read coils (valves), discrete inputs (level sensors) and input registers (water level)
    rr_co = client.read_coils(0, 2, unit=1)
    # print(rr_co.bits)
    rr_di = client.read_discrete_inputs(0, 2, unit=1)
    # print(rr_di.bits)
    rr_ir = client.read_input_registers(0, 1, unit=1)
    print("inlet: %s outlet: %s low: %s hi: %s level: %f" % (str(rr_co.bits[0]),str(rr_co.bits[1]),
                                                             str(rr_di.bits[0]),str(rr_di.bits[1]),rr_ir.registers[0]/100.0))

def analyze_tank_state(client, state):
    '''
    read state of remote water tank via modbus and analyze the state, which is returned in the TankState object
    :param client: handle for remote modbus server
    :param state: TanksState object that contains device states
    :return:
    '''
    # ----------------------------------
    # VALVE STATE
    #----------------------------------
    rr_co = client.read_coils(0, 2, unit=1)
    i = rr_co.bits[0] # input valve
    o = rr_co.bits[1] # output valve
    # print("bits=%s i=%s o=%s"%(str(rr_co.bits),str(i),str(o)))

    if not (i) and not (o):
        vs = "VS_ALL_CLOSED"
    elif not(i) and o:
        vs= "VS_DRAINING"
    elif i and not(o):
        vs = "VS_FILLING"
    elif i and o:
        vs = "VS_ALL_OPEN"
    state.valve_state = vs

    # ----------------------------------
    # SENSOR STATE
    # ----------------------------------
    # read hi and lo water sensors
    rr_di = client.read_discrete_inputs(0, 2, unit=1)
    lo = rr_di.bits[0]  # low water sensor
    hi = rr_di.bits[1]  # hi water sensor

    # check sensors: lo and hi can't be on at same time if they are, there's a sensor failure
    if lo and hi:
        ss = "SS_ERROR"
    else:
        ss = "SS_OK"
    state.sensor_state = ss

    # ----------------------------------
    # WATER LEVEL
    # ----------------------------------
    # read water level, check for max/full or min/empty condition
    rr_ir = client.read_input_registers(0, 1, unit=1)
    water_level_percent = float(rr_ir.registers[0]/100.0)
    # check for full or empty tank -- this will be sign of error
    max=min=False
    if water_level_percent >= 99.0:
        max=True
    elif water_level_percent <= 1.0:
        min=True
    else:
        max = min = False

    if max:
         wl = "WL_MAX"
    elif hi:
        wl = "WL_HI_MARK"
    elif min:
        wl = "WL_MIN"
    elif lo:
        wl = "WL_LO_MARK"
    else:
        wl = "WL_IN_LIMITS"
    state.water_level_state = wl

    # ----------------------------------
    # OPERATING STATE
    # ----------------------------------

    wl = state.water_level_state
    vs = state.valve_state

    if wl == "WL_MAX": # tank is full
        if vs == "VS_FILLING": # why are you still filling it???
            os = "OS_FILLING_MAX"
        elif vs == "VS_DRAINING": # yes, should be draining it
            os = "OS_DRAINING"
        else:
            os = "OS_UNKNOWN"
        state.operating_state = os
        return

    if wl == "WL_HI_MARK": # water level is above hi water mark
        if vs == "VS_FILLING": # why are you still filling??
            os = "OS_FILLING_HI"
        elif vs == "VS_DRAINING":
            os = "OS_DRAINING"
        else:
            os = "OS_UNKNOWN"
        state.operating_state = os
        return

    if wl == "WL_IN_LIMITS": # water level is between lmits, do whatever you're doing
        if vs == "VS_FILLING":
            os = "OS_FILLING"
        elif vs == "VS_DRAINING":
            os = "OS_DRAINING"
        else:
            os = "OS_UNKNOWN"
        state.operating_state = os
        return

    if wl == "WL_LO_MARK ": # water level below low water mark
        if vs == "VS_FILLING": # filling is a good idea
            os = "OS_FILLING"
        elif vs == "VS_DRAINING":
            os = "OS_DRAINING_LO" # stop that!!
        else:
            os = "OS_UNKNOWN"
        state.operating_state = os
        return

    if wl == "WL_MIN": # water level below low water mark
        if vs == "VS_FILLING": # filling is a good idea
            os = "OS_FILLING"
        elif vs == "VS_DRAINING":
            os = "OS_DRAINING_MIN" # stop that!!
        else:
            os = "OS_UNKNOWN"
        state.operating_state = os
        return

    # if we reached this point without returning, there's a problem
    state.operating_state = "OS_UNKNOWN"
    return

# this function acts on the state information
def control_operation(client,state):

    os = state.operating_state
    vs = state.valve_state
    wl = state.water_level_state

    # if we're draining or filling the tank and we're within limits (or headed in the right direction
    # to get out of a limit problem) then there's nothing to do
    if os == "OS_DRAINING" or os == "OS_FILLING":
        return

    # if we've crossed the hi water sensor or filled the tank completely and we're still filling, we need to stop this
    # right away. Might want to throw an error if we're somehow filling with tank 100% full
    if os == "OS_FILLING_HI" or os == "OS_FILLING_MAX":
        input_valve(client,"close")
        output_valve(client,"open")
        return

    # if we've crossed the low threshold or drained the tank, start filling
    if os == "OS_DRAINING_LO" or os == "OS_DRAINING_MIN":
        output_valve(client,"close")
        input_valve(client,"open")
        return

    # if for some reason, we don't know what the system is doing, try to take a guess and get it going in the right direction
    if os == "OS_UNKNOWN":
        # if water level is low, let's try filling it. If it's high, try draining
        wl = state.water_level_state
        if wl=="WL_MIN" or wl=="WL_LO_MARK" or wl=="WL_IN_LIMITS":
            # try filling
            output_valve(client,"close")
            input_valve(client,"open")
        elif wl=="WL_MAX" or wl=="WL_HI_MARK":
            # try draining
            input_valve(client,"close")
            output_valve(client,"open")


def main():
    logging.basicConfig()
    log = logging.getLogger()
    # log.setLevel(logging.DEBUG)
    log.setLevel(logging.CRITICAL)

    # change the IP address and port as needed
    client = ModbusUdpClient('localhost',port=5020)
    # client = ModbusTcpClient('localhost', port=5020)
    # client = ModbusTcpClient('172.25.44.38', port=5020)
    client.connect()
    running = True
    state = TankState()

    while running:
        analyze_tank_state(client, state)
        control_operation(client,state)
        #print("%s %s %s %s"%(state.water_level_state, state.valve_state,state.operating_state,state.sensor_state))
        time.sleep(1)

main()

