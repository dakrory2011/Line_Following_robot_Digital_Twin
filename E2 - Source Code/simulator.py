#!/usr/bin/env python3
from __future__ import print_function
import struct
import sys
import argparse
import math

PythonGateways = 'pythonGateways/'
sys.path.append(PythonGateways)

import VsiCommonPythonApi as vsiCommonPythonApi
import VsiTcpUdpPythonGateway as vsiEthernetPythonGateway

class MySignals:
    def __init__(self):
        self.v = 0
        self.omega = 0

        self.theta = 0
        self.x = 0
        self.y = 0


srcMacAddress = [0x12,0x34,0x56,0x78,0x9A,0xAA]
controllerMacAddress = [0x12,0x34,0x56,0x78,0x9A,0xAB]
plotterMacAddress = [0x12,0x34,0x56,0x78,0x9A,0xAC]

srcIpAddress = [192,168,1,1]
controllerIpAddress = [192,168,1,2]
plotterIpAddress = [192,168,1,3]

ControllerSocketPortNumber0 = 5001
SimulatorSocketPortNumber1 = 5003

Simulator0 = 0
Plotter1 = 1


class Simulator:

    def __init__(self,args):

        self.componentId = 0
        self.localHost = args.server_url
        self.domain = args.domain
        self.portNum = 50101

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


    def mainThread(self):

        dSession = vsiCommonPythonApi.connectToServer(
            self.localHost,self.domain,self.portNum,self.componentId)

        vsiEthernetPythonGateway.initialize(
            dSession,self.componentId,bytes(srcMacAddress),bytes(srcIpAddress))

        try:

            vsiCommonPythonApi.waitForReset()

            self.updateInternalVariables()

            self.establishTcpUdpConnection()

            print("Waiting for first packet from Controller...")

            while self.mySignals.v == 0.0 and not vsiCommonPythonApi.isStopRequested():

                receivedData = vsiEthernetPythonGateway.recvEthernetPacket(
                    ControllerSocketPortNumber0)

                if receivedData[3] != 0:
                    self.decapsulateReceivedData(receivedData)


            nextExpectedTime = vsiCommonPythonApi.getSimulationTimeInNs()

            while vsiCommonPythonApi.getSimulationTimeInNs() < self.totalSimulationTime:

                self.updateInternalVariables()

                if vsiCommonPythonApi.isStopRequested():
                    raise Exception("stopRequested")

                if vsiEthernetPythonGateway.isTerminationOnGoing():
                    print("Termination is on going")
                    break

                if vsiEthernetPythonGateway.isTerminated():
                    print("Application terminated")
                    break


                receivedData = vsiEthernetPythonGateway.recvEthernetPacket(
                    ControllerSocketPortNumber0)

                if receivedData[3] != 0:
                    self.decapsulateReceivedData(receivedData)


                # ===== CURVED PATH KINEMATICS =====

                dt = self.simulationStep / 1e9

                v = self.mySignals.v
                omega = self.mySignals.omega
                theta = self.mySignals.theta

                if abs(omega) < 1e-6:

                    self.mySignals.x += v * math.cos(theta) * dt
                    self.mySignals.y += v * math.sin(theta) * dt

                else:

                    R = v / omega

                    self.mySignals.x += R * (
                        math.sin(theta + omega*dt) - math.sin(theta)
                    )

                    self.mySignals.y -= R * (
                        math.cos(theta + omega*dt) - math.cos(theta)
                    )


                self.mySignals.theta += omega * dt


                # ===== SEND STATE =====

                self.sendEthernetPacketTocontroller()
                self.sendEthernetPacketToplotter()  # <-- theta now included


                print("\n+=simulator+=")
                print("VSI time:",vsiCommonPythonApi.getSimulationTimeInNs(),"ns")

                print("Inputs")
                print("v =",self.mySignals.v)
                print("omega =",self.mySignals.omega)

                print("Outputs")
                print("theta =",self.mySignals.theta)
                print("x =",self.mySignals.x)
                print("y =",self.mySignals.y)
                print("\n")


                self.updateInternalVariables()

                nextExpectedTime += self.simulationStep

                if vsiCommonPythonApi.getSimulationTimeInNs() >= nextExpectedTime:
                    continue

                if nextExpectedTime > self.totalSimulationTime:

                    remainingTime = (
                        self.totalSimulationTime
                        - vsiCommonPythonApi.getSimulationTimeInNs()
                    )

                    vsiCommonPythonApi.advanceSimulation(remainingTime)
                    break

                vsiCommonPythonApi.advanceSimulation(
                    nextExpectedTime
                    - vsiCommonPythonApi.getSimulationTimeInNs()
                )


            if vsiCommonPythonApi.getSimulationTimeInNs() < self.totalSimulationTime:
                vsiEthernetPythonGateway.terminate()


        except Exception as e:

            if str(e) == "stopRequested":

                print("Terminate signal received")

                vsiCommonPythonApi.advanceSimulation(
                    self.simulationStep+1)

            else:

                print("An error occurred:",str(e))


        except:

            vsiCommonPythonApi.advanceSimulation(self.simulationStep+1)





    def establishTcpUdpConnection(self):

        if self.clientPortNum[Simulator0] == 0:

            self.clientPortNum[Simulator0] = vsiEthernetPythonGateway.tcpConnect(
                bytes(controllerIpAddress),
                ControllerSocketPortNumber0
            )

        if self.clientPortNum[Plotter1] == 0:

            self.clientPortNum[Plotter1] = vsiEthernetPythonGateway.tcpListen(
                SimulatorSocketPortNumber1
            )


    def decapsulateReceivedData(self,receivedData):

        self.receivedDestPortNumber = receivedData[0]
        self.receivedSrcPortNumber = receivedData[1]
        self.receivedNumberOfBytes = receivedData[3]

        self.receivedPayload = [0]*self.receivedNumberOfBytes

        for i in range(self.receivedNumberOfBytes):
            self.receivedPayload[i] = receivedData[2][i]

        receivedPayload = bytes(self.receivedPayload)

        if self.receivedSrcPortNumber == ControllerSocketPortNumber0:

            self.mySignals.v,receivedPayload = self.unpackBytes('d',receivedPayload)
            self.mySignals.omega,receivedPayload = self.unpackBytes('d',receivedPayload)



    def sendEthernetPacketTocontroller(self):

        bytesToSend = bytes()

        bytesToSend += self.packBytes('d',self.mySignals.theta)
        bytesToSend += self.packBytes('d',self.mySignals.x)
        bytesToSend += self.packBytes('d',self.mySignals.y)

        vsiEthernetPythonGateway.sendEthernetPacket(
            ControllerSocketPortNumber0,
            bytesToSend
        )


    def sendEthernetPacketToplotter(self):

        bytesToSend = bytes()

        # <-- تعديل: ارسال theta للplotter
        bytesToSend += self.packBytes('d',self.mySignals.theta)
        bytesToSend += self.packBytes('d',self.mySignals.x)
        bytesToSend += self.packBytes('d',self.mySignals.y)

        vsiEthernetPythonGateway.sendEthernetPacket(
            self.clientPortNum[Plotter1],
            bytesToSend
        )


    def packBytes(self,signalType,signal):

        if signalType == 'd':
            return struct.pack('=d',signal)

        elif signalType == 'f':
            return struct.pack('=f',signal)

        else:
            raise Exception('Unsupported type')


    def unpackBytes(self,signalType,packedBytes):

        if signalType == 'd':
            return struct.unpack('=d',packedBytes[:8])[0],packedBytes[8:]

        elif signalType == 'f':
            return struct.unpack('=f',packedBytes[:4])[0],packedBytes[4:]

        else:
            raise Exception('Unsupported type')


    def updateInternalVariables(self):

        self.totalSimulationTime = vsiCommonPythonApi.getTotalSimulationTime()
        self.stopRequested = vsiCommonPythonApi.isStopRequested()
        self.simulationStep = vsiCommonPythonApi.getSimulationStep()





def main():

    inputArgs = argparse.ArgumentParser(" ")

    inputArgs.add_argument(
        '--domain',
        metavar='D',
        default='AF_UNIX'
    )

    inputArgs.add_argument(
        '--server-url',
        metavar='CO',
        default='localhost'
    )

    args = inputArgs.parse_args()

    simulator = Simulator(args)

    simulator.mainThread()


if __name__ == '__main__':
    main()