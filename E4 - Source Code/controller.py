#!/usr/bin/env python3
from __future__ import print_function
import struct
import sys
import argparse
import math
import numpy as np

PythonGateways = 'pythonGateways/'
sys.path.append(PythonGateways)

import VsiCommonPythonApi as vsiCommonPythonApi
import VsiTcpUdpPythonGateway as vsiEthernetPythonGateway


class MySignals:
    def __init__(self):
        # Inputs from simulator
        self.theta = 0
        self.x = 0
        self.y = 0

        # Outputs to simulator
        self.v = 0
        self.omega = 0


srcMacAddress = [0x12,0x34,0x56,0x78,0x9A,0xAB]
simulatorMacAddress = [0x12,0x34,0x56,0x78,0x9A,0xAA]

srcIpAddress = [192,168,1,2]
simulatorIpAddress = [192,168,1,1]

ControllerSocketPortNumber0 = 5001
Simulator0 = 0


class Controller:

    def __init__(self,args):

        self.componentId = 1
        self.localHost = args.server_url
        self.domain = args.domain
        self.portNum = 50102

        self.simulationStep = 0
        self.stopRequested = False
        self.totalSimulationTime = 0

        self.receivedNumberOfBytes = 0
        self.receivedPayload = []

        self.numberOfPorts = 1
        self.clientPortNum = [0]*self.numberOfPorts

        self.mySignals = MySignals()

        # ===== PID GAINS =====
        self.kp_x = 1.5
        self.ki_x = 0.0
        self.kd_x = 0.5

        self.kp_y = 1.5
        self.ki_y = 0.0
        self.kd_y = 0.5


        # ===== Curved Path (Quarter Circle) =====
        self.path_radius = 5.0
        self.path_center = (5.0,5.0)

        self.num_path_points = 200

        self.path_points = [
            (
                self.path_center[0] + self.path_radius*math.cos(theta),
                self.path_center[1] + self.path_radius*math.sin(theta)
            )
            for theta in np.linspace(0,math.pi/2,self.num_path_points)
        ]

        self.current_target_idx = 0

        # PID memory
        self.integral_x = 0
        self.integral_y = 0

        self.prev_error_x = 0
        self.prev_error_y = 0

        self.position_tolerance = 0.05


    def mainThread(self):

        dSession = vsiCommonPythonApi.connectToServer(
            self.localHost,
            self.domain,
            self.portNum,
            self.componentId
        )

        vsiEthernetPythonGateway.initialize(
            dSession,
            self.componentId,
            bytes(srcMacAddress),
            bytes(srcIpAddress)
        )

        try:

            vsiCommonPythonApi.waitForReset()

            self.updateInternalVariables()

            self.establishTcpUdpConnection()

            nextExpectedTime = vsiCommonPythonApi.getSimulationTimeInNs()

            while vsiCommonPythonApi.getSimulationTimeInNs() < self.totalSimulationTime:

                # ==================================================
                # 1️⃣ RECEIVE STATE FROM SIMULATOR FIRST
                # ==================================================

                receivedData = vsiEthernetPythonGateway.recvEthernetPacket(
                    self.clientPortNum[Simulator0]
                )

                if receivedData[3] != 0:
                    self.decapsulateReceivedData(receivedData)


                # ==================================================
                # 2️⃣ SELECT TARGET POINT
                # ==================================================

                if self.current_target_idx < len(self.path_points)-1:
                    x_target,y_target = self.path_points[self.current_target_idx]
                else:
                    x_target,y_target = self.path_points[-1]


                error_x = x_target - self.mySignals.x
                error_y = y_target - self.mySignals.y

                distance_to_target = math.hypot(error_x,error_y)


                if distance_to_target < self.position_tolerance and self.current_target_idx < len(self.path_points)-1:
                    self.current_target_idx += 1


                # ==================================================
                # 3️⃣ PID CONTROLLER
                # ==================================================

                dt = self.simulationStep * 1e-9

                if self.current_target_idx == len(self.path_points)-1 and distance_to_target < self.position_tolerance:

                    self.mySignals.v = 0
                    self.mySignals.omega = 0

                else:

                    self.integral_x += error_x*dt
                    self.integral_y += error_y*dt

                    derivative_x = (error_x - self.prev_error_x)/dt if dt>0 else 0
                    derivative_y = (error_y - self.prev_error_y)/dt if dt>0 else 0


                    u_x = self.kp_x*error_x + self.ki_x*self.integral_x + self.kd_x*derivative_x
                    u_y = self.kp_y*error_y + self.ki_y*self.integral_y + self.kd_y*derivative_y


                    self.mySignals.v = math.sqrt(u_x**2 + u_y**2)

                    desired_theta = math.atan2(u_y,u_x)

                    self.mySignals.omega = desired_theta - self.mySignals.theta


                    self.prev_error_x = error_x
                    self.prev_error_y = error_y


                # ==================================================
                # 4️⃣ SEND COMMANDS TO SIMULATOR
                # ==================================================

                self.sendEthernetPacketTosimulator()


                # ==================================================
                # DEBUG PRINT
                # ==================================================

                print("\n+=controller+=")
                print("VSI time:",vsiCommonPythonApi.getSimulationTimeInNs())
                print("Inputs:")
                print("theta =",self.mySignals.theta)
                print("x =",self.mySignals.x)
                print("y =",self.mySignals.y)
                print("Outputs:")
                print("v =",self.mySignals.v)
                print("omega =",self.mySignals.omega)


                nextExpectedTime += self.simulationStep

                if vsiCommonPythonApi.getSimulationTimeInNs() >= nextExpectedTime:
                    continue

                vsiCommonPythonApi.advanceSimulation(
                    nextExpectedTime - vsiCommonPythonApi.getSimulationTimeInNs()
                )


        except Exception as e:
            print(e)


    # ==================================================
    # CONNECTION
    # ==================================================

    def establishTcpUdpConnection(self):

        if self.clientPortNum[Simulator0] == 0:

            self.clientPortNum[Simulator0] = vsiEthernetPythonGateway.tcpListen(
                ControllerSocketPortNumber0
            )


    # ==================================================
    # RECEIVE DATA
    # ==================================================

    def decapsulateReceivedData(self,receivedData):

        receivedNumberOfBytes = receivedData[3]

        receivedPayload = [0]*receivedNumberOfBytes

        for i in range(receivedNumberOfBytes):
            receivedPayload[i] = receivedData[2][i]

        receivedPayload = bytes(receivedPayload)

        self.mySignals.theta,receivedPayload = self.unpackBytes('d',receivedPayload)
        self.mySignals.x,receivedPayload = self.unpackBytes('d',receivedPayload)
        self.mySignals.y,receivedPayload = self.unpackBytes('d',receivedPayload)


    # ==================================================
    # SEND DATA
    # ==================================================

    def sendEthernetPacketTosimulator(self):

        bytesToSend = bytes()

        bytesToSend += self.packBytes('d',self.mySignals.v)
        bytesToSend += self.packBytes('d',self.mySignals.omega)

        vsiEthernetPythonGateway.sendEthernetPacket(
            self.clientPortNum[Simulator0],
            bytes(bytesToSend)
        )


    # ==================================================
    # PACK / UNPACK
    # ==================================================

    def packBytes(self,signalType,signal):

        return struct.pack('='+signalType,signal)


    def unpackBytes(self,signalType,packedBytes):

        numBytes = struct.calcsize(signalType)

        unpacked = struct.unpack('='+signalType,packedBytes[0:numBytes])[0]

        packedBytes = packedBytes[numBytes:]

        return unpacked,packedBytes


    def updateInternalVariables(self):

        self.totalSimulationTime = vsiCommonPythonApi.getTotalSimulationTime()
        self.stopRequested = vsiCommonPythonApi.isStopRequested()
        self.simulationStep = vsiCommonPythonApi.getSimulationStep()



def main():

    inputArgs = argparse.ArgumentParser(" ")

    inputArgs.add_argument('--domain',default='AF_UNIX')
    inputArgs.add_argument('--server-url',default='localhost')

    args = inputArgs.parse_args()

    controller = Controller(args)

    controller.mainThread()


if __name__ == '__main__':
    main()