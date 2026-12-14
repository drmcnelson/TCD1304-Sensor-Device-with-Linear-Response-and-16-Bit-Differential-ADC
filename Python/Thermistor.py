#!/usr/bin/python

"""
Thermistor.py

Mitchell C. Nelson (c) 2021-2026

This version:  October 31. 2026

"""

__author__    = "Mitchell C. Nelson, PhD"
__copyright__ = "Copyright 2021-2026, Mitchell C, Nelson"
__version__   = "0.1"
__email__     = "drmcnelson@gmail.com"
__status__    = "beta testing"

__all__ = [ 'THERMISTORCONTROLLER' ]

from datetime import datetime
from time import sleep, time

from itertools import count

import numpy as np

import sys
import select

import traceback

def stackdump():
    for line in traceback.format_stack():
        print(line.strip())        


def input_ready():
    return (sys.stdin in select.select([sys.stdin], [], [], 0)[0])

class Thermistor:

    """
    Thermistor class

    Definitions:

        Circuit:
          V_r  reference voltage
          R_r  reference resistor value
          V_T  voltage reading between the thermistor and R_r

          highside:   V_r - thermistor - (V_T) - R_r - gnd
          lowside:    V_r - R_r - (V_T) - thermistor - gnd

        Thermistor parameters:
          T_0  reference temperature
          R_0  nominal resistance
          B    thermistor constant

    """

    _ids = count(0)

    def __init__( self, B = 3950., R_0 = 100000., R_r = 100000., V_r = 2.048, T_0 = 298.15, highside=True):

        self.B = B
        self.R_0 = R_0
        self.T_0 = T_0
        self.R_r = R_r
        self.V_r = V_r

        self.highside = highside
        if highside:
            # Thermistor between Vref and analog input
            self._R_from_V = self._R_from_V_highside
        else:
            # Thermistor between analog input and ground
            self._R_from_V = self._R_from_V_lowside

        # results of measurements
        self.T = None
        self.dT = 0.

        self.t = None
        self.dt = 0.
        
        self.V = None
        self.dV = 0.
    
    def __str__(self):
        if self.T is None:
            return 'T %s dT %.4g B %.5g R_0 %.5g R_r %.5g V_r %.3f T_0 %.4f'%(
                str(self.T), self.dT, self.B, self.R_0, self.R_r, self.V_r, self.T_0 )
        elif self.Tsave is None:
            return 'T %.4g dT %.4g B %.5g R_0 %.5g R_r %.5g V_r %.3f T_0 %.3f V %.4f read-at %s'%(
                self.T, self.dT, self.B, self.R_0, self.R_r, self.V_r, self.T_0, self.V,
                self.t.strftime('%Y-%m-%d.%H%M%S.%f') )
        else:
            return 'T %.4g dT %.4g B %.5g R_0 %.5g R_r %.5g V_r %.3f T_0 %.3f V %.4f read-at %s Tsaved %.4g'%(
                self.T, self.dT, self.B, self.R_0, self.R_r, self.V_r, self.T_0, self.V,
                self.t.strftime('%Y-%m-%d.%H%M%S.%f'),
                self.Tsave )

    def _R_from_V_highside( self, V_T ):
        return self.R_r * ( (self.V_r/V_T) - 1.)

    def _R_from_V_lowside( self, V_T ):
        return self.R_r / ( (self.V_r/V_T) - 1.)
    
    def _thermistorfunction_( self, V_T ):
        R_T = self._R_from_V( V_T )
        Tkelvin = self.B/(np.log(R_T/self.R_0)+(self.B/self.T_0))
        return Tkelvin - 273.15

    def temperatureC(self, V):
        T = self._thermistorfunction_( V )
        T = round(T,3)
        return T
        
    def temperatureC_tracked(self, V, t):
        
        T = self._thermistorfunction_( V )
        T = round(T,3)

        if T is None:
            print( "temperature is None")
            return None,None,None,None

        if self.T is None:
            self.dT = 0.
            self.dt = 0.
            self.dV = 0.

        else:
            self.dT = round( (T - self.T), 3 )
            self.dt = (t - self.t).total_seconds()
            self.dV = V - self.V
            
        self.T = T
        self.t = t
        self.V = V
        
        if self.dt and self.dT:
            rate = self.dT/self.dt
        else:
            rate = 0.

        print(f"Temperature {self.T:.3f}C, change = {self.dT:.3f}C in {self.dt:.1f}s = {(rate*60):.2f}C/min")

        return self.T, self.dT, self.dt, rate
    
    def wait_cooling(self,Tgoal,readvoltage,interval=30.0,interruptible=True):

        try:
            interval = float(interval)
        except Exception as e:
            print("wait cooling, error on interval", interval, e)
            return False
        
        V = readvoltage()
        t = datetime.now()
        T,dT,dt,rate = self.temperatureC_tracked(V,t)

        if T is None:
            return False
        
        stalled = 0
        
        while Tgoal is None or T > Tgoal:
            sleep(interval)
            V = readvoltage()
            t = datetime.now()
            T,dT,dt,rate = self.temperatureC_tracked(V,t)
            
            if T is None:
                return False
            
            if round(dT,2) >= 0:
                stalled += 1
                if stalled > 2:
                    print("not cooling")
                    return Tgoal is None
            else:
                stalled = 0
            
            if interruptible and input_ready():
                return False
        
        return True
        
    def wait_warming(self,Tgoal,readvoltage,interval=30.0,interruptible=True):

        V = readvoltage()
        t = datetime.now()
        T,dT,dt,rate = self.temperatureC_tracked(V,t)

        if T is None:
            return False
        
        try:
            interval = float(interval)
        except Exception as e:
            print("wait warming, error on interval", interval, e)
            return False
        
        stalled = 0
        
        while Tgoal is None or T < Tgoal:
            sleep(interval)
            V = readvoltage()
            t = datetime.now()
            T,dT,dt,rate = self.temperatureC_tracked(V,t)

            if T is None:
                return False
            
            if round(dT,2) <= 0:
                stalled += 1
                if stalled > 2:
                    return Tgoal is None
                    return True
            else:
                stalled = 0
            
            if interruptible and input_ready():
                return False
        
        return True
        
        
