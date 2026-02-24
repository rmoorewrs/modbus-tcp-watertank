#! /usr/bin/env python
'''
watertank-simulator.py

Simulates a simple water tank with some I/O devices controlled over modbus/TCP.
This script contains the watertank model, the display and the modbus TCP server/slave interface.

Start the simulator first, then the controller. Once started, the model maintains it's own state, including:
- water level
- high and low level sensors
- input and output valves
- display

The model starts with the tank 50% full, with both input and output valves closed, so it won't do anything until a modbus
client (watertank-controller.py) is connected.

Note: this task spawn a couple of threads and doesn't die very gracefully, so you might need to clean up with ps and kill

Dependencies: pymodbus, pygame

author: Rich Moore, richard.moore@windriver.com Sept 9, 2017
'''
from __future__ import print_function
from __future__ import division
from pymodbus.server.sync import StartUdpServer
from pymodbus.server.sync import StartTcpServer
from pymodbus.device import ModbusDeviceIdentification
from pymodbus.datastore import ModbusSequentialDataBlock
from pymodbus.datastore import ModbusSlaveContext, ModbusServerContext
from pymodbus.transaction import ModbusRtuFramer
import logging
import threading
import time
import pygame
from pygame.locals import *

class ModbusHandle(object):
    def __init__(self,modbus_context,modbus_log,modbus_identity):
        # modbus objects
        self.mb_context = modbus_context
        self.mb_log = modbus_log
        self.mb_identity = modbus_identity

class WatertankState(object):
    def __init__(self):
        self.tankCapacityGallons = 10000.0
        self.inFlowRateGPS = 100.0
        self.outFlowRateGPS = 200.0
        self.waterLevelPercent=50.0
        self.waterLevelGallons=self.tankCapacityGallons*self.waterLevelPercent/100.0
        self.inValveState=False # True=open, False=closed
        self.outValveState=False # True=open, False=closed
        self.lowWaterSensorState=False
        self.hiWaterSensorState=False


class WatertankDisplay(object):
    '''
    Note on pygame Screen coordinates:
    - upper left corner is 0,0
    - lower right corner is 640,480
    '''

    def __init__(self,tank_state, scrWd=640,scrHt=480,tankWd=300,):

        #initialize pygame stuff
        pygame.init()
        self.scrWd = scrWd
        self.scrHt = scrHt
        self.screen = pygame.display.set_mode((self.scrWd, self.scrHt))
        pygame.display.set_caption("Water Tank")
        # self.font = pygame.font.SysFont('arial', 10)
        # blueFont=font.render("Blue",True,(0,0,0))
        self.background = pygame.Surface(self.screen.get_size())
        self.background = self.background.convert()

        # define size of water tank
        self.mainBorder = 10
        self.tankWallWd = 4
        self.tankBoxWd = tankWd
        self.tankBoxHt = self.scrHt - 2 * self.mainBorder
        self.tankX = (self.scrWd - self.tankBoxWd) / 2
        self.tankY = self.mainBorder

        # define full water in tank
        self.waterBoxWd = self.tankBoxWd-2*self.tankWallWd
        self.waterBoxHt = self.tankBoxHt-2*self.tankWallWd
        self.waterX = (self.scrWd-self.waterBoxWd)/2
        self.waterY = self.tankY+self.tankWallWd

        # define the void box (easier to calculate) as water drains
        self.voidBoxWd=self.waterBoxWd
        self.voidBoxHtMax=self.waterBoxHt
        self.voidBoxHt=1
        self.voidX=self.waterX
        self.voidY=self.waterY
        self.percentFull=tank_state.waterLevelPercent

        #define inlet and outlet pipes
        self.outPipeDia=40
        self.inPipeDia=20
        self.inValveOpen=tank_state.inValveState
        self.outValveOpen=tank_state.outValveState

        # hi and low mark lines
        self.hiMarkY = self.tankY + self.tankBoxHt - int(0.9*self.tankBoxHt)
        self.loMarkY = self.tankY + self.tankBoxHt - int(0.1*self.tankBoxHt)

    def render(self,tank_state):
        self.percentFull=tank_state.waterLevelPercent
        self.inValveOpen = tank_state.inValveState
        self.outValveOpen = tank_state.outValveState

        self.background.fill((0, 0, 0))
        self.screen.fill((0, 0, 0))
        self.screen.blit(self.background, (0, 0))

        # Draw Tank and water, these are static
        pygame.draw.rect(self.screen, (255, 255, 255), ((self.tankX, self.tankY), (self.tankBoxWd, self.tankBoxHt)))
        pygame.draw.rect(self.screen, (0, 0, 255), ((self.waterX, self.waterY), (self.waterBoxWd, self.waterBoxHt)))

        self.voidBoxHt = self.voidBoxHtMax * (1.0 - self.percentFull / 100.0)
        # Draw void at top of tank, this is what grows (because it matches pygame's coordinates)
        pygame.draw.rect(self.screen, (64, 64, 64), ((self.voidX, self.voidY), (self.voidBoxWd, self.voidBoxHt)))

        # Draw inlet pipe
        pygame.draw.rect(self.screen, (192, 192, 192), (
            (self.tankX + 20, 0), (20, self.scrHt - 2 * self.mainBorder - self.tankWallWd)))
        if self.inValveOpen:
            pygame.draw.rect(self.screen, (0, 0, 255), (
                (self.tankX + 20 + 2, 0), (20 - 4, self.scrHt - self.mainBorder - self.tankWallWd)))
            self.arrow(self.tankX + 26, self.tankY + 30, 50, 12, 'down')

        # Draw outlet pipe
        pygame.draw.rect(self.screen, (192, 192, 192), (
            (self.tankX + self.tankBoxWd, self.tankY + self.tankBoxHt - self.outPipeDia - self.mainBorder),
            (self.scrWd - self.tankBoxWd, self.outPipeDia)))
        if self.outValveOpen:
            pygame.draw.rect(self.screen, (0, 0, 255), (
            (self.tankX + self.tankBoxWd - 2 * self.tankWallWd, self.tankY + self.tankBoxHt - self.outPipeDia - self.mainBorder - 2),
            (self.scrWd - self.tankBoxWd - 4, self.outPipeDia)))
            self.arrow(self.tankX + self.tankBoxWd + 10, self.tankBoxHt - self.outPipeDia / 2 - 5, 70, 20, 'right')

        # draw hi water sensor
        pygame.draw.line(self.screen,0xff0000,(50,self.hiMarkY), (self.tankX,self.hiMarkY), 2)
        if tank_state.hiWaterSensorState:
            color = 0xff0000 # red if sensor is tripped, green if OK
        else:
            color = 0x00ff00
        pygame.draw.circle(self.screen,color,(50,self.hiMarkY),15,0)

        # draw low water sensor
        pygame.draw.line(self.screen, 0xff0000, (50, self.loMarkY), (self.tankX, self.loMarkY), 2)
        if tank_state.lowWaterSensorState:
            color = 0xff0000 # red if sensor is tripped, green if OK
        else:
            color = 0x00ff00
        pygame.draw.circle(self.screen, color, (50,self.loMarkY), 15,0)
        pygame.display.flip()

    # def arrow(self,x,y,wd,ht,dir):
    def arrow(self,x,y,len,wd,dir):
        lineWd=wd/2
        if dir=='right': # right
            pygame.draw.polygon(self.screen, (0, 255, 0),
                            ((x,y),
                             (x, y+lineWd),
                             (x+len, y+lineWd),
                             (x+len, y+lineWd+wd/2),
                             (x+len+wd, y+lineWd/2),
                             (x+len, y-wd/2),
                             (x+len, y)))
        elif dir=='down': # down
            pygame.draw.polygon(self.screen, (0, 255, 0),
                                ((x, y),
                                 (x + lineWd, y),
                                 (x + lineWd, y + len),
                                 (x + lineWd + wd/2, y + len),
                                 (x + lineWd/2, y + len + wd),
                                 (x - wd/2, y +len),
                                 (x, y + len)))

modbus_func_dict = {
    2 : "di",
    3 : "hr",
    4 : "ir",
    5 : "co"
}

# worker function to update the watertank model state and update the display periodically
def watertank_update_task(tank_display, tank_state, period):
    count=0
    while True:
        # calculate current flow rate, change in water level, etc for watertank tank_state
        # we're not worried about being that realistic, so period is the delta time between calls

        # compute flow rate based on valve states
        if tank_state.inValveState == True: # True = open, water flowing in
            inflowGPS = tank_state.inFlowRateGPS
        else:
            inflowGPS = 0

        if tank_state.outValveState == True: # True = open, water flowing out
            outflowGPS = tank_state.outFlowRateGPS
        else:
            outflowGPS = 0
        netflowGPS = inflowGPS-outflowGPS

        # calculate delta in water level and update state
        delta_water_gallons = period * netflowGPS # time is in seconds, flow rates are in gallons per second
        tank_state.waterLevelGallons += delta_water_gallons
        if tank_state.waterLevelGallons > tank_state.tankCapacityGallons:
            tank_state.waterLevelGallons = tank_state.tankCapacityGallons
        elif tank_state.waterLevelGallons <= 0:
            tank_state.waterLevelGallons = 0
        tank_state.waterLevelPercent = float(100.0*tank_state.waterLevelGallons/tank_state.tankCapacityGallons)

        # update display
        tank_display.render(tank_state)

        time.sleep(period)



'''
Define modbus functions for the water tank controller

Coils (discrete outputs):
co0 = inlet valve state. True = open (allows water to flow into tank) False=closed
co1 = outlet valve state True = open (water can leave the tank) False = closed

Discrete inputs:
di0 = low water sensor
di1 = high water sensor

input registers:
ireg0 = water level (0-10000)

holding registers:
not used

'''

# This is a worker thread that updates the modbus slave/server variables
def watertank_modbus_interface_task(mb, state, period):
    slave_id = 0x00
    address = 0x00

    #initialize state of modbus server to match the water tank state
    vals = [0]*16
    # set coil values, function=5
    vals[0] = state.inValveState
    vals[1] = state.outValveState
    mb.mb_context[slave_id].setValues(5,address,vals)

    # set discrete input values, function=2
    vals[0] = state.lowWaterSensorState
    vals[1] = state.hiWaterSensorState
    mb.mb_context[slave_id].setValues(2,address,vals)

    # set input register values, function=4
    vals[0] = int(state.waterLevelPercent * 100)
    mb.mb_context[slave_id].setValues(4,address,vals)


    while True:
        mb.mb_log.debug("updating water tank context")

        # read coil values. The state of the valves is set by the modbus client/Master
        register = 5
        co_vals = mb.mb_context[slave_id].getValues(register, address, count=2)

        #print("watertank_modbus_interface_task: co_vals=",end=' ')
        #print (co_vals)
        if (co_vals[0] != state.inValveState):
            print("watertank_modbus_interface_task: inValveOpen state changed")
        state.inValveState = co_vals[0]
        if (co_vals[1] != state.outValveState):
            print("watertank_modbus_interface_task: outValveOpen state changed")
        state.outValveState = co_vals[1]
        #print(co_vals)

        mb.mb_log.debug("new co values: " + str(co_vals))

        # update discrete input values
        register = 2
        di_vals = mb.mb_context[slave_id].getValues(register, address, count=2)

        # di[0] represents the low water sensor, di[1] the high water (90%) sensor
        if state.waterLevelPercent <= 10: # set the low water sensor
            di_vals[0]=True
            state.lowWaterSensorState = True
        else:
            di_vals[0]=False
            state.lowWaterSensorState = False

        if state.waterLevelPercent >= 90: # set the 90% full sensor
            di_vals[1]=True
            state.hiWaterSensorState = True
        else:
            di_vals[1]=False
            state.hiWaterSensorState = False

        mb.mb_context[slave_id].setValues(register,address,di_vals)
        mb.mb_log.debug("new hold regs values: " + str(di_vals))

        # write holding register values
        #register = 3
        #hold_regs = context[slave_id].getValues(register, address, count=8)
        #hold_regs = [v + 1 for v in hold_regs]
        #log.debug("new hold regs values: " + str(hold_regs))
        #context[slave_id].setValues(register, address, hold_regs)

        # write input register values
        register = 4
        ir_vals = mb.mb_context[slave_id].getValues(register, address, count=1)
        # update the current water level. note that 100.0% is represented as integer 10000
        ir_vals[0] = int(state.waterLevelPercent * 100)
        mb.mb_log.debug("new input regs values: " + str(ir_vals))
        mb.mb_context[slave_id].setValues(register, address, ir_vals)

        time.sleep(period)

def modbus_init():
    # modbus initializations
    # initialize modbus slave data store
    # ---------------------------------------------------------------------------#
    store = ModbusSlaveContext(
        di=ModbusSequentialDataBlock(0, [0] * 100),
        co=ModbusSequentialDataBlock(0, [0] * 100),
        hr=ModbusSequentialDataBlock(0, [0] * 100),
        ir=ModbusSequentialDataBlock(0, [0] * 100))
    context = ModbusServerContext(slaves=store, single=True)
    # ---------------------------------------------------------------------------#
    # configure the service logging
    # ---------------------------------------------------------------------------#

    logging.basicConfig()
    log = logging.getLogger()
    # log.setLevel(logging.DEBUG)
    log.setLevel(logging.CRITICAL)

    # ---------------------------------------------------------------------------#
    # initialize the modbus server information
    # ---------------------------------------------------------------------------#
    identity = ModbusDeviceIdentification()
    identity.VendorName = 'Pymodbus'
    identity.ProductCode = 'watertank'
    identity.VendorUrl = 'http://github.com/riptideio/pymodbus/'
    identity.ProductName = 'Water Tank Controller/Modbus Server'
    identity.ModelName = 'WaterMinder 1000'
    identity.MajorMinorRevision = '1.0'

    return ModbusHandle(context, log, identity)




def main():
    mb_handle = modbus_init() # initialize modbus server
    tank_state = WatertankState() # create object with state variables
    tank_display = WatertankDisplay(tank_state, 640, 480, 400) # initialize the watertank display

    # Start task ties the modbus server/slave to the watertank model
    period = 0.9
    watertank_modbus_interface = threading.Thread(target=watertank_modbus_interface_task, args=(mb_handle, tank_state, period,))
    watertank_modbus_interface.start()

    # start the thread that updates the state of the watertank model and displays the equivalent
    period = 0.5
    watertank_model_update = threading.Thread(target=watertank_update_task, args=(tank_display, tank_state, period,))
    watertank_model_update.start()

    # start the modbus server. Change the IP address and port as needed.
    # StartTcpServer(mb_handle.mb_context, identity=mb_handle.mb_identity, address=("192.168.11.44", 5020))
    StartUdpServer(mb_handle.mb_context, identity=mb_handle.mb_identity, address=("localhost", 5020))


main()

