#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
Created on Mar 2026

TNLCd_driver_v5
Tested @ Ubuntu 24.04

@author: Martin Bielak
bielak@optics.upol.cz
"""

#!/usr/bin/env python
# -*- coding: utf-8 -*-

import serial
import time
import sys
import numpy as np
import itertools
import platform

class LCDDriver:

    # Class Constants (Configuration)
    maxPeriod = 99999.
    minPeriod = 1000.
    okString = 'OK'
    errString = ''
    baudRate = 115200

    # Math Utilities (Static methods for pure math/logic not requiring serial port)
    sigma1 = np.array([[1., 0.], [0., -1.]])
    sigma2 = np.array([[0., 1.], [1., 0.]])
    sigma3 = np.array([[0., -1j], [1j, 0.]])
    sigma = np.array([sigma1, sigma2, sigma3])

    # Math Helper Methods
    @staticmethod
    def stokesFromAngles(theta_, phi_):
        return np.array([
            np.cos(theta_),
            np.sin(theta_)*np.cos(phi_),
            np.sin(theta_)*np.sin(phi_)
            ])

    @staticmethod
    def stokesFromRho(rho_):
        return np.real(np.array([
            np.trace(np.dot(rho_, LCDDriver.sigma1)),
            np.trace(np.dot(rho_, LCDDriver.sigma2)),
            np.trace(np.dot(rho_, LCDDriver.sigma3))
            ]))

    @staticmethod
    def rhoFromStokes(stokes_):
        return np.array([
            [1+stokes_[0], stokes_[1]-1j*stokes_[2]],
            [stokes_[1]+1j*stokes_[2], 1-stokes_[0]]
            ])/2.

    @staticmethod
    def ADCtoVpp(val):
        vref = 4.096
        grain = 6
        offset = 0.003
        Vpp = grain*vref/32768.*float(val) + offset
        return Vpp

    @staticmethod
    def VppToADC(Vpp):
        vref = 4.096
        grain = 6
        offset = 0.003
        if Vpp < offset:
            Vpp = offset
        code = (Vpp - offset)/(grain*vref/32768.)
        code = round(code)
        if code > 32768/2 - 1:
            code = 32768/2
            print ('To hight Vpp - set MAX = 12.29Vpp')
            code = 32768/2 - 1
        return code

    @staticmethod
    def ReturnBestPerm(timeTable):
        if(len(timeTable) == 4):
            limit = 3
            LCd_states = ('T1','T2','T3','T4')
            product1 = list(itertools.permutations(LCd_states, 4))
        elif(len(timeTable) == 6):
            limit = 5
            LCd_states = ('H','V','D','A','R','L')
            product1 = list(itertools.permutations(LCd_states, 6))
        else:
            print ('Wrong TimeTable dimension')
            return ([0,0])

        analTimeTable = []
        for j in range(len(product1)):
            time = 0
            for i in range(limit):
                time = time + timeTable[LCd_states.index(product1[j][i]),LCd_states.index(product1[j][i+1])]
            time = time + timeTable[LCd_states.index(product1[j][limit]),LCd_states.index(product1[j][0])]
            analTimeTable.append(time)

        #print (analTimeTable)
        return ([product1[analTimeTable.index(min(analTimeTable))],min(analTimeTable)])

    def __init__(self, port, initial_frequency):
        """
        Initializes the LCd Driver connection based on OS and sets initial frequency.

        Args:
            port: Serial port identifier (integer, port=1 for 'COM1' or 'ttyUSB1')
            initial_frequency: Frequency to set immediately after init
        """
        self._ser = None  # Store serial object here
        self.os_info = platform.system()
        self.port = port

        print ('OS = ' + self.os_info)

        if self.os_info == 'Linux':
            self.LinuxDriverInit(port)
        elif self.os_info == 'Windows':
            print ('OS = Windows')
            # In Class, we handle string conversion internally to match original logic
            self.WinDriverInit(port)
        else:
            print ('unknown OS')
        self.set_frequency_to_all(initial_frequency)

    def __del__(self): # body of destructor
        """Close TNLCd driver."""
        self._ser.close()
        print ("TNLCd on port " +str(self.port) + " - serial port closed")

    def LinuxDriverInit(self, port):
        """Linux specific init wrapper."""
        try:
            self._ser = serial.Serial('/dev/ttyUSB'+str(port), baudrate=self.baudRate,
                                      bytesize=8, parity=serial.PARITY_NONE,
                                      stopbits=serial.STOPBITS_ONE, timeout=1)
            # Perform communication handshake
            b = False
            c = 1
            while b == False:
                print ('Communication test...')
                b = self._check_init(c)
                c += 1
            return self._ser
        except Exception as e:
            print ('Could not open the communication port. Please check if the port number in your source code matches the USB number in your OS.')
            sys.exit('Communication Error.')

    def WinDriverInit(self, port):
        """Windows specific init wrapper."""
        try:
            self._ser = serial.Serial('COM'+str(port), baudrate=self.baudRate,
                                      bytesize=8, parity=serial.PARITY_NONE,
                                      stopbits=serial.STOPBITS_ONE, timeout=1)
            # Perform communication handshake
            b = False
            c = 1
            while b == False:
                print ('Communication test...')
                b = self._check_init(c)
                c += 1
        except Exception as e:
            print ('Could not open the communication port. Please check if the port number in your source code matches the USB number in your OS.')
            sys.exit('Communication Error.')

    def _check_init(self, counter):
        """Helper for Init retry logic."""
        if counter > 10:
            print ('Could not establish the communication with the driver. Please check the settings and try again.')
            sys.exit("Connection Error.")

        command = "init\n"
        self._ser.write(str.encode(command))
        self._ser.flush()
        response = self._read_line().decode("utf-8").strip()

        if response.split() == self.errString.split():
            print ("Communication test successful.")
            b = True
        else:
            b = False
            print ("Error. Next attemp...")
        return b

    def _read_line(self):
        """Read and return a single line from serial."""
        return self._ser.readline()

    # ==============================================================================
    # Frequency Management Methods
    # ==============================================================================

    def set_frequency(self, iD, f):
        """Sets frequency for specific driver ID."""
        if float(f) == self.read_frequency(iD):
            print ('NO CHANGE NEEDED - Frequency is '+str(f)+' Hz (id = ' + str(iD) + ').')
            return (0)

        try:
            t=10.**6/(float(f))
            self._ser.flush()
        except Exception as e:
            t = 1000.
            print ('An Error occurred, could not set frequency. The frequency will be set to 1 kHz')

        if t > self.maxPeriod:
            print ('Too low frequency required. Setting to approx. 10 Hz (t = 99 999 us)')
            t = self.maxPeriod
            f = 1/(t*10**(-6))
        if t < self.minPeriod:
            print ('Too high frequency required. Setting to approx. 1 kHz (t = 1000 us)')
            t = self.minPeriod
            f = 1/(t*10**(-6))

        t = int(t)
        iD = int(iD)

        self._ser.write(str.encode('setper ' + str(iD) + ' '+str(t)+'\n'))
        response = self._read_line().decode("utf-8").strip()

        if response != self.okString:
            print ('Error - can not set frequency, LCd return - ' + str(response))
            time.sleep(3)
            self.set_frequency(iD, f) # Recursive retry
        else:
            f = self.read_frequency(iD)
            print ('Setting frequency ' + str(f))
            print ('Frequency set to '+str(f)+' Hz (t = ' + str(t)+ 'us) (id = ' + str(iD) + ').')

    def save_frequency(self, iD, f):
        """Saves configuration for specific driver ID."""
        # Set frequency first
        self.set_frequency(iD, f)

        try:
            t=10.**6/(float(f))
        except Exception:
            t = 1000.
            print ('An Error occurred, could not set frequency. The frequency will be set to 1 kHz')

        if t > self.maxPeriod:
            print ('Too low frequency required. Setting to approx. 10 Hz (t = 99 999 us)')
            t = self.maxPeriod
            f = 1/(t*10**(-6))
        if t < self.minPeriod:
            print ('Too high frequency required. Setting to approx. 1 kHz (t = 1000 us)')
            t = self.minPeriod
            f = 1/(t*10**(-6))

        t = int(t)
        iD = int(iD)

        self._ser.write(str.encode('saveper ' + str(iD) + ' '+str(t)+'\n'))
        response = self._read_line().decode("utf-8").strip()

        if response != self.okString:
            print ('Error - can not save frequency, LCd return - ' + str(response))
            time.sleep(3)
            self.save_frequency(iD, f) # Recursive retry
        else:
            f = self.read_saved_frequency(iD)
            print ('Setting frequency ' + str(f))
            print ('Frequency '+str(f)+' Hz (t = ' + str(t)+ 'us) is saved (id = ' + str(iD) + ').')

    def set_frequency_to_all(self, f):
        """Sets frequency for all drivers."""
        try:
            t=10.**6/(float(f))
        except Exception:
            t = 1000.
            print ('An Error occurred, could not set frequency. The frequency will be set to 1 kHz')

        if t > self.maxPeriod:
            print ('Too low frequency required. Setting to approx. 10 Hz (t = 99 999 us)')
            t = self.maxPeriod
            f = 1/(t*10**(-6))
        if t < self.minPeriod:
            print ('Too high frequency required. Setting to approx. 1 kHz (t = 1000 us)')
            t = self.minPeriod
            f = 1/(t*10**(-6))

        t = int(t)

        self._ser.write(str.encode('gsetper '+str(t)+'\n'))
        print ('Frequency set to '+str(f)+' Hz (t = ' + str(t)+ 'us) for all drivers.')

    # ==============================================================================
    # Read Operations Methods
    # ==============================================================================

    def read_frequency(self, iD):
        """Reads current frequency for specific driver ID."""
        try:
            iD  = int(iD)
            self._ser.write(str.encode('getper ' + str(iD ) + '\n'))
            response = self._read_line().decode("utf-8").strip()
            # Check if valid integer response for period
            t_str = response.split()[0] # Assume first token is time period
            try:
                t = int(t_str)
                f = 1./(t*10**(-6))
            except Exception:
                f = 'Err'
            return (f)
        except Exception as e:
             print("Error reading frequency:", e)
             return 'Err'

    def read_saved_frequency(self, iD):
        """Reads saved/starting frequency for specific driver ID."""
        try:
            iD  = int(iD)
            self._ser.write(str.encode('getsvdper ' + str(iD ) + '\n'))
            response = self._read_line().decode("utf-8").strip()
            t_str = response.split()[0]
            try:
                t = int(t_str)
                f = 1./(t*10**(-6))
            except Exception:
                f = 'Err'
            return (f)
        except Exception as e:
             print("Error reading saved frequency (supported only on FW 2.01):", e)
             return 'Err'

    def read_vpp(self, iD, label):
        """Reads Vpp values for a given label."""
        label_str = str(label).lower()
        self._ser.write(str.encode('readv ' + str(iD) + ' '+label_str+'\n'))
        self._ser.flush()
        response = self._read_line().decode("utf-8").strip()

        data = []
        parts = response.split(" ")
        for part in parts:
            try:
                val = float(part)
                data.append(self.ADCtoVpp(val))
            except Exception:
                pass
        return (data)

    def read_vpp_dac(self, iD, label):
        """Reads Vpp DAC values."""
        label_str = str(label).lower()
        self._ser.write(str.encode('readv ' + str(iD) + ' '+label_str+'\n'))
        self._ser.flush()
        response = self._read_line().decode("utf-8").strip()

        data = []
        parts = response.split(" ")
        for part in parts:
            try:
                data.append(float(part))
            except:
                pass
        return (data)

    def read_projection(self, iD, label):
        """Reads projection state and converts to Rho."""
        label_str = str(label).lower()
        self._ser.write(str.encode('reads ' + str(iD) + ' '+label_str+'\n'))
        self._ser.flush()
        response = self._read_line().decode("utf-8").strip().split(";")

        stokes = []
        for part in response:
            try:
                stokes.append(float(part))
            except Exception:
                print ("Read proj - error")
                return ('ReadProj err')

        try:
            rho = self.rhoFromStokes(stokes)
            return ([stokes, rho])
        except Exception:
            print ('ReadProj err')
            return ('ReadProj err')

    def read_all_info(self, iD, label):
        """Reads all info string."""
        label_str = str(label).lower()
        self._ser.write(str.encode('read ' + str(iD) + ' '+label_str+'\n'))
        self._ser.flush()
        response = self._read_line().decode("utf-8").strip()
        return (response)

    def read_status(self, iD):
        """Reads current status."""
        iD  = int(iD)
        self._ser.write(str.encode('status ' + str(iD ) + '\n'))
        self._ser.flush()
        response = self._read_line().decode("utf-8").strip()
        return (response)

    def read_fw_version(self, iD):
        """Reads firmware version."""
        iD  = int(iD)
        self._ser.write(str.encode('fwver ' + str(iD ) + '\n'))
        response = self._read_line().decode("utf-8").strip()
        try:
            return float(response)
        except Exception:
            return -1.0

    def read_uid(self, iD):
        """Reads unique identifier."""
        print ('Only single TNLC device may be connected.')
        self._ser.write(str.encode('getuid\n'))
        response = self._read_line().decode("utf-8").strip()
        return (response)

    def read_time_table_6(self, iD):
        """Reads time table for FW 2.10+."""
        iD  = int(iD)
        try:
            verFW = self.read_fw_version(iD)
        except Exception:
            verFW = -1 # Default

        corrFactor = 10.0 if verFW < 2.10 else 1000000.0

        self._ser.write(str.encode('readtt6 ' + str(iD ) + '\n'))
        self._ser.flush()
        response = self._read_line().decode("utf-8").strip().split(';')

        timeTable = np.zeros((6,6))
        index = 0
        for i in range(6):
            for j in range(6):
                try:
                    val = float(response[index])
                    timeTable[i,j] = (val/corrFactor)/1000
                except Exception:
                    timeTable[i,j] = 0.0
                index += 1
        return (timeTable)

    def read_time_table_4(self, iD):
        """Reads time table for smaller dimension."""
        iD  = int(iD)
        try:
            verFW = self.read_fw_version(iD)
        except Exception:
            verFW = -1

        corrFactor = 10.0 if verFW < 2.10 else 1000000.0

        self._ser.write(str.encode('readtt4 ' + str(iD ) + '\n'))
        self._ser.flush()
        response = self._read_line().decode("utf-8").strip().split(';')

        timeTable = np.zeros((4,4))
        index = 0
        for i in range(4):
            for j in range(4):
                try:
                    val = float(response[index])
                    timeTable[i,j] = (val/corrFactor)/1000
                except Exception:
                    timeTable[i,j] = 0.0
                index += 1
        return (timeTable)

    # ==============================================================================
    # Projection Setting and Time Management Methods
    # ==============================================================================

    def set_projection(self, iD, label, printOut=True):
        """Sets projection for specific driver."""
        label_str = str(label).lower()
        self._ser.write(str.encode('set ' + str(iD) + ' ' + label_str + '\n'))
        self._ser.flush()
        response = self._read_line().decode("utf-8").strip()

        if response != self.okString:
            print ('Error - can not set label' + str(label))
            time.sleep(3)
            self.set_projection(iD, label, printOut) # Retry
        else:
            if printOut:
                status = self.read_status(iD)
                print ('Set label = ' + str(status) + ' -- ' + str(response))

    def set_projection_no_check(self, iD, label):
        """Sets projection without checking response (fast)."""
        label_str = str(label).lower()
        self._ser.write(str.encode('set ' + str(iD) + ' ' + label_str + '\n'))

    def transmission_time(self, status, label, timeTable):
        """Calculates transmission time between states."""
        safeTime = 2
        status_str = str(status).lower()
        label_str = str(label).lower()

        if status_str == label_str:
            return(0)

        LCd_states = []
        if(len(timeTable) == 4):
            LCd_states = ('t1','t2','t3','t4')
            try:
                i = LCd_states.index(status_str)
                j = LCd_states.index(label_str)
            except ValueError: # Original was 'except:' (IndexError), keeping logic generic
                return (safeTime)
        elif(len(timeTable) == 6):
            LCd_states = ('h','v','d','a','r','l')
            try:
                i = LCd_states.index(status_str)
                j = LCd_states.index(label_str)
            except ValueError:
                return (safeTime)
        else:
            print ('Wrong TimeTable dimension')
            return (safeTime)

        transmitionTime = timeTable[i,j]
        if transmitionTime == 0:
            transmitionTime = safeTime
        return (transmitionTime)

    def set_projection_wait(self, iD, label, timeTable, calibOffset=1, printOut=False):
        """Sets projection and waits for transition."""
        status = self.read_status(iD)
        label_str = str(label).lower()

        # Original used SetProj internally which has retry logic.
        self.set_projection(iD, label, printOut)

        transmitionTime = self.transmission_time(status, label_str, timeTable)
        time.sleep(transmitionTime * calibOffset)

        if printOut:
            print (transmitionTime)

    # ==============================================================================
    # Mass Setting Methods (All Drivers)
    # ==============================================================================

    def set_projection_all(self, iDList, labelList):
        """Sets projection for a list of drivers."""
        if len(iDList) == len(labelList):
            commands = []
            for i in range(0, len(iDList)):
                cmd = str.encode('fset ' + str(iDList[i]) + ' ' + str(labelList[i].lower()) + '\n')
                commands.append(cmd)

            for cmd in commands:
                self._ser.write(cmd)
            print ('Seting labels for TNLCd:'  + str(iDList))
        else:
            print ('Len of iDList =! len of labelList')

    def set_projection_all_wait(self, iDList, labelList, timeTableList):
        """Sets projection and waits for all transitions."""
        self.set_projection_all(iDList, labelList)

        timeList = []
        if (len(iDList) == len(labelList) == len(timeTableList)):
            for i in range(0, len(iDList)):
                status = self.read_status(iDList[i])
                label_str = str(labelList[i]).lower()
                timeTable = timeTableList[i]
                timeList.append(self.transmission_time(status, label_str, timeTable))
        else:
            print ('Len of iDList =! len of labelList =! len of timeTableList')

        transmitionTime = max(timeList) if timeList else 0
        print (transmitionTime)
        time.sleep(transmitionTime)

    # ==============================================================================
    # Voltage Control Methods
    # ==============================================================================

    def flush_buffers(self):
        """Clears serial buffers."""
        try:
            self._ser.readlines()
            self._ser.readline()
            self._ser.flush()
        except Exception as e:
            pass

    def set_vpp(self, iD, listVpp, printOut=True):
        """Sets Voltage Peak to Peak for a driver."""
        try:
            self.flush_buffers()
        except:
            pass

        listVal = []
        try:
            for val in listVpp:
                listVal.append(self.VppToADC(val))
        except Exception:
            print ('Error - len of the Vpp list != 4')

        if len(listVal) == 4:
            cmd_str = 'setv ' + str(iD) + ' ' + str(int(listVal[0])) + ' ' + str(int(listVal[1])) + \
                      ' ' + str(int(listVal[2])) + ' ' + str(int(listVal[3])) + '\n'
            self._ser.write(str.encode(cmd_str))
            self._ser.flush()
            response = self._read_line().decode("utf-8").strip()

            if printOut:
                print ('TNLCd returned ' + str(response))

            if response != self.okString:
                print (listVpp)
                print ('Error - can not set Vpp - iD ' + str(iD) + ' returned ' + str(response) + '!')
                time.sleep(3)
                self.set_vpp(iD, listVpp) # Retry

        return (listVal)

    # ==============================================================================
    # Generic Command Methods
    # ==============================================================================

    def save_string(self, string):
        """Saves a string command to the driver."""
        try:
            self.flush_buffers()
        except:
            pass

        self._ser.write(str.encode(string + '\n'))
        time.sleep(.5)
        response = self._read_line().decode("utf-8").strip()
        print (response)

    def close(self):
        """Closes the serial connection."""
        if hasattr(self, '_ser') and self._ser is not None:
            try:
                self._ser.close()
                print ('Driver Connection Closed.')
            except Exception as e:
                print ('Error closing port:', e)


if __name__ == "__main__":
    # This block shows how to use the class. You can remove it if not needed in your main script.
    print("To use this class, instantiate: driver = LCDDriver(port=1)")

    # ==============================================================================
    # Generic Command Methods
    # ==============================================================================

    port = 1 #port: Serial port identifier (integer, port=1 for 'COM1' or 'ttyUSB1')
    frequency = 1000
    iD = 18 #TNLCd device ID
    LCd = LCDDriver(port = port, initial_frequency = frequency)

    #Set frequencies on a target LCd (id)
    LCd.set_frequency(iD,frequency)

    #Sets the same frequency to all connected LCd devices on a common bus
    LCd.set_frequency_to_all(frequency)

    #LCd.save_frequency(iD,frequency)

    time.sleep(2)
    #Read the current frequency from the required LCd (id)
    f = LCd.read_frequency(iD)
    print ('Current frequency is ' + str(f))

    #Read the stored starting frequency from the required LCd (id)
    f = LCd.read_saved_frequency(iD)
    print ('Initializing frequency is: ' + str(f))

    #Return the value of the voltages applied to LCc for the given label
    voltages = LCd.read_vpp(iD,'h')
    print (voltages)

    #Check ADC val to Vpp conversion
    print (LCd.ADCtoVpp(16000))

    #Check Vpp to ADC val conversion
    print (LCd.VppToADC(12.003))

    #Return the projector for the given LCd and label
    [stokes,rho] = LCd.read_projection(iD,'H')
    print (rho)
    print (stokes)

    #Returns all saved records for the given LCd and label
    allInfo = LCd.read_all_info(iD, 'h')
    print (allInfo)

    #Return device status (label set or manual mode)
    status = LCd.read_status(iD)
    print (status)

    #Return the transition table for 6 Pauli states
    table6 = LCd.read_time_table_6(iD)
    print (table6)
    print (len(table6))
    [bestPerm6, bestTime6] = LCd.ReturnBestPerm(table6)
    print (bestPerm6)
    print (bestTime6)

    #Return the transition table for 4 SIC states
    table4 = LCd.read_time_table_4(iD)
    print (table4)
    print (len(table4))
    [bestPerm4, bestTime4] = LCd.ReturnBestPerm(table4)
    print (bestPerm4)
    print (bestTime4)

    #Set Vpp to the given module
    listVpp = [10,10,10,0]
    LCd.set_vpp(iD,listVpp)

    #Set up projectors for multiple LCDs
    iDList = [1,2]
    labelList =  ['h','V']
    LCd.set_projection_all(iDList,labelList)
    print(LCd.read_status(1))

    #Set the projector to the given LCD
    LCd.set_projection(iD,'v')
    print (LCd.read_status(1))

    #Set the projector on the given TNLCd and wait the necessary time for the transition
    LCd.set_projection_wait(iD,'h',table6)

    #Set up projectors for multiple LCds and wait the longest time
    iDList = [1,2]
    labelList =  ['H','t1']
    timeTableList = [table6,table4]
    LCd.set_projection_all_wait(iDList,labelList,timeTableList)
    print(LCd.read_status(iD))

    #Ukonceni komunikace
    del LCd
