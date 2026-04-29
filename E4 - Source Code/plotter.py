
#!/usr/bin/env python3
from __future__ import print_function
import struct
import sys
import argparse
import os
import traceback
import math
import random

PythonGateways = 'pythonGateways/'
sys.path.append(PythonGateways)
sys.path.append(os.getcwd())

import VsiCommonPythonApi as vsiCommonPythonApi
import VsiTcpUdpPythonGateway as vsiEthernetPythonGateway

try:
    from realTimePlotter import RealTimePlotter
    REALTIME_PLOTTER_AVAILABLE = True
except Exception:
    print("Warning: could not import realTimePlotter -> real-time plotting disabled.")
    traceback.print_exc()
    REALTIME_PLOTTER_AVAILABLE = False


class MySignals:
    def __init__(self):
        self.theta = 0.0
        self.x = 0.0
        self.y = 0.0


srcMacAddress = [0x12,0x34,0x56,0x78,0x9A,0xAC]
simulatorMacAddress = [0x12,0x34,0x56,0x78,0x9A,0xAA]

srcIpAddress = [192,168,1,3]
simulatorIpAddress = [192,168,1,1]

SimulatorSocketPortNumber0 = 5003
Plotter0 = 0


class Plotter:

    def __init__(self,args):

        self.componentId = 2
        self.localHost = args.server_url
        self.domain = args.domain
        self.portNum = 50103

        self.simulationStep = 0
        self.stopRequested = False
        self.totalSimulationTime = 0

        self.receivedNumberOfBytes = 0
        self.receivedPayload = []

        self.numberOfPorts = 2
        self.clientPortNum = [0]*self.numberOfPorts

        self.receivedDestPortNumber = 0
        self.receivedSrcPortNumber = 0

        self.expectedNumberOfBytes = 0
        self.mySignals = MySignals()

        self.plotter = None

        # ===== TARGET =====
        self.target_x = 10.0
        self.target_y = 5.0
        self.Noise_STD = 0.01  # Standard deviation of noise
        self.noisy_x = 0.0
        self.noisy_y = 0.0
        

        # ===== MAX VALUES =====
        self.max_x = -float('inf')
        self.max_y = -float('inf')

        # ===== KPI =====
        self.settling_time_x = None
        self.settling_time_y = None

        self.settling_threshold = 0.05
        self.settling_window = 20

        self.error_x_log = []
        self.error_y_log = []

        self.steady_state_error_x = 0
        self.steady_state_error_y = 0


    def mainThread(self):

        dSession = vsiCommonPythonApi.connectToServer(
            self.localHost,
            self.domain,
            self.portNum,
            self.componentId)

        vsiEthernetPythonGateway.initialize(
            dSession,
            self.componentId,
            bytes(srcMacAddress),
            bytes(srcIpAddress))

        try:

            vsiCommonPythonApi.waitForReset()
            self.updateInternalVariables()

            if REALTIME_PLOTTER_AVAILABLE:
                try:
                    print("Initializing RealTimePlotter...")
                    self.plotter = RealTimePlotter(buffer_size=2000,update_frequency=1)
                    print("RealTimePlotter initialized.")
                except:
                    traceback.print_exc()
                    self.plotter=None

            self.establishTcpUdpConnection()

            nextExpectedTime = vsiCommonPythonApi.getSimulationTimeInNs()

            while(vsiCommonPythonApi.getSimulationTimeInNs() < self.totalSimulationTime):

                current_time = vsiCommonPythonApi.getSimulationTimeInNs()*1e-9

                try:
                    if self.plotter:
                        self.plotter.update_data(
                            current_time,
                            self.noisy_x,
                            self.noisy_y,
                            self.mySignals.theta)
                except:
                    traceback.print_exc()

                self.updateInternalVariables()

                receivedData = vsiEthernetPythonGateway.recvEthernetPacket(
                    SimulatorSocketPortNumber0)

                if(receivedData[3] != 0):
                    self.decapsulateReceivedData(receivedData)

                # ===== UPDATE MAX VALUES =====
                if self.mySignals.x > self.max_x:
                    self.max_x = self.mySignals.x

                if self.mySignals.y > self.max_y:
                    self.max_y = self.mySignals.y

                # ===== ERROR =====
                self.noisy_x = self.mySignals.x + random.gauss(0,self.Noise_STD) 
                self.noisy_y = self.mySignals.y + random.gauss(0,self.Noise_STD)
                error_x = abs(self.noisy_x - self.target_x)
                error_y = abs(self.noisy_y - self.target_y)

                self.error_x_log.append(error_x)
                self.error_y_log.append(error_y)

                # ===== SETTLING TIME =====
                if len(self.error_x_log) > self.settling_window and self.settling_time_x is None:
                    if max(self.error_x_log[-self.settling_window:]) < self.settling_threshold:
                        self.settling_time_x = current_time

                if len(self.error_y_log) > self.settling_window and self.settling_time_y is None:
                    if max(self.error_y_log[-self.settling_window:]) < self.settling_threshold:
                        self.settling_time_y = current_time

                # ===== STEADY STATE ERROR =====
                self.steady_state_error_x = error_x
                self.steady_state_error_y = error_y

                # ===== OVERSHOOT =====
                overshoot_x = max(0, self.max_x - self.target_x)
                overshoot_y = max(0, self.max_y - self.target_y)

                print("\n+=plotter+=")
                print("time:",current_time)
                print("x:",self.mySignals.x," y:",self.mySignals.y," theta:",self.mySignals.theta)

                print("\n--- KPI X ---")
                print("max_x:",self.max_x)
                print("overshoot_x:",overshoot_x)
                print("settling_time_x:",self.settling_time_x)
                print("steady_state_error_x:",self.steady_state_error_x)

                print("\n--- KPI Y ---")
                print("max_y:",self.max_y)
                print("overshoot_y:",overshoot_y)
                print("settling_time_y:",self.settling_time_y)
                print("steady_state_error_y:",self.steady_state_error_y)

                nextExpectedTime += self.simulationStep

                if(vsiCommonPythonApi.getSimulationTimeInNs() >= nextExpectedTime):
                    continue

                vsiCommonPythonApi.advanceSimulation(
                    nextExpectedTime - vsiCommonPythonApi.getSimulationTimeInNs())

        except:
            traceback.print_exc()


    def establishTcpUdpConnection(self):

        if(self.clientPortNum[Plotter0] == 0):

            self.clientPortNum[Plotter0] = vsiEthernetPythonGateway.tcpConnect(
                bytes(simulatorIpAddress),
                SimulatorSocketPortNumber0)

        if(self.clientPortNum[Plotter0] == 0):
            print("Connection error")
            exit()


    def decapsulateReceivedData(self,receivedData):

        self.receivedDestPortNumber = receivedData[0]
        self.receivedSrcPortNumber = receivedData[1]
        self.receivedNumberOfBytes = receivedData[3]

        self.receivedPayload = [0]*(self.receivedNumberOfBytes)

        for i in range(self.receivedNumberOfBytes):
            self.receivedPayload[i] = receivedData[2][i]

        if(self.receivedSrcPortNumber == SimulatorSocketPortNumber0):

            receivedPayload = bytes(self.receivedPayload)

            self.mySignals.theta,receivedPayload = self.unpackBytes('d',receivedPayload)
            self.mySignals.x,receivedPayload = self.unpackBytes('d',receivedPayload)
            self.mySignals.y,receivedPayload = self.unpackBytes('d',receivedPayload)


    def unpackBytes(self,signalType,packedBytes):

        numBytes = 8
        unpackedVariable = struct.unpack('=d',packedBytes[0:numBytes])[0]
        packedBytes = packedBytes[numBytes:]

        return unpackedVariable,packedBytes


    def updateInternalVariables(self):

        self.totalSimulationTime = vsiCommonPythonApi.getTotalSimulationTime()
        self.stopRequested = vsiCommonPythonApi.isStopRequested()
        self.simulationStep = vsiCommonPythonApi.getSimulationStep()


def main():

    inputArgs = argparse.ArgumentParser(" ")

    inputArgs.add_argument('--domain',
        metavar='D',
        default='AF_UNIX')

    inputArgs.add_argument('--server-url',
        metavar='CO',
        default='localhost')

    args = inputArgs.parse_args()

    plotter = Plotter(args)

    plotter.mainThread()


if __name__ == '__main__':
    main()