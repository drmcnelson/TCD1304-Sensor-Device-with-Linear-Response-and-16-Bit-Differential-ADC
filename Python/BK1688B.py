#!/usr/bin/python

__author__    = "Mitchell C. Nelson, PhD"
__copyright__ = "Copyright 2021, Mitchell C, Nelson"
__version__   = "0.2"
__email__     = "drmcnelson@gmail.com"
__status__    = "alpha testing"


import serial

from threading import Lock, Semaphore, Thread
from queue import SimpleQueue, Empty

from itertools import count

class BK1688BDevice:
    """
    Class for the BK1688B Serial USB device.  Initialize with path to the device.

    Note this version has maxvolts = 12 for the 12V coolers.  But we should not run above 

    """
    
    _ids = count(0)
    
    def __init__( self, ser='/dev/ttyUSB0', baudrate=9600, 
                  readtimeout=1., writetimeout=1., minvolts=0.9, maxvolts=6.0, maxcurrent=20., debug=False ):

        self.serPort = serial.Serial(  ser,
                                       baudrate=9600,
                                       bytesize=serial.EIGHTBITS,
                                       parity=serial.PARITY_NONE,
                                       stopbits=serial.STOPBITS_ONE,
                                       timeout=readtimeout,
                                       xonxoff=False,
                                       rtscts=False,
                                       write_timeout=writetimeout,
                                       dsrdtr=False, inter_byte_timeout=None )

        self.debug = debug
        
        self.version = None

        self.minvolts = minvolts
        self.maxvolts = maxvolts
        self.maxcurrent = maxcurrent
        
        self.vset,self.cset = self.readsettings()
        print( 'settings', self.vset, self.cset )

        self.vdisplay,self.cdisplay, self.controlmode = self.readdisplay()
        print( 'display', self.vdisplay, self.cdisplay, self.controlmode )

    def __str__(self):

        self.vset,self.cset = self.readsettings()
        self.vdisplay,self.cdisplay, self.controlmode = self.readdisplay()
        
        return 'set %.2fV %.2fA display %.2fV %.2fA control %s'%(
            self.vset,self.cset,self.vdisplay,self.cdisplay,self.controlmode )

    def close(self):
        self.setvolts( 0.9 )
        
    def list( self ):

        self.vset,self.cset = self.readsettings()
        print( 'settings', self.vset, self.cset )

        self.vdisplay,self.cdisplay, self.controlmode = self.readdisplay()
        print( 'display', self.vdisplay, self.cdisplay, self.controlmode )


    def setoff( self ):
        print( 'bk1688b setting output OFF' )
        try:
            self.serPort.write( 'SOUT1\r'.encode() )
        except Exception as e:
            print( 'ERROR: setoff', e )
            return False
        
        response = self.read()
        if response != 'OK':
            print( 'ERROR: setoff, not success' )
            return False
        
    def seton( self ):
        print( 'bk1688b setting output ON' )
        try:
            self.serPort.write( 'SOUT0\r'.encode() )
        except Exception as e:
            print( 'ERROR: seton', e )
            return False
        
        response = self.read()
        if response != 'OK':
            print( 'ERROR: seton, not success' )
            return False

    def setcurrent( self, current ):
        
        print( 'bk1688b setting current', current )
        try:
            command = 'CURR%03d\r'%( current * 10 )
            self.serPort.write( command.encode() )
        except Exception as e:
            print( 'ERROR: setcurrent', current, e )
            return False
        
        response = self.read()
        if response != 'OK':
            print( 'ERROR: setcurrent', current, 'not success' )
            return False

        return True

    def incrementvolts( self, step, min=0.9, max=15.0 ):

        print( 'bk1688b increment volts', step )
        
        vset,cset = self.readsettings()
        
        return self.setvolts( vset + step )
       
    def setvolts( self, volts ):

        volts = round( volts, 1 )

        print( 'bk1688b setting volts', volts )

        if volts > self.maxvolts:
            print( 'maxvolts is', self.maxvolts )
            return False

        if volts < self.minvolts:
            print( 'minvolts is', self.minvolts )
            return False
        
        try:
            command = 'VOLT%03d\r'%( volts * 10 )
            self.serPort.write( command.encode() )
        except Exception as e:
            print( 'ERROR: setvolts', volts, e )
            return False
        
        response = self.read()
        if response != 'OK':
            print( 'ERROR: setvolts', volts, 'not success' )
            return False

        return True
        
    def readsettings( self ):
        resp = self.command( 'GETS' )
        try:
            v = float( resp[0:3] ) / 10.
            c = float( resp[3:6] ) / 10.
        except Exception as e:
            print( 'converting GETS', resp, e )
            v = None
            c = None
        return v, c

    def readdisplay( self ):
        controlmodes = [ 'CV', 'CC' ]
        resp = self.command( 'GETD' )
        try:
            v = float( resp[0:4] ) / 100.
            c = float( resp[4:8] ) / 100.
            m = int( resp[8] )
            m = controlmodes[m]
        except Exception as e:
            print( 'converting GETD', resp, e )
            v = None
            c = None
            m = None
        return v, c, m

    def command( self, command ):
        command += '\r'
        self.serPort.write( command.encode() )
        response = self.read()
        retv = None
        while response != 'OK':
            retv = response
            response = self.read()
        return retv

    def read( self ):

        try:
            b = self.serPort.read_until( b'\r' )
            if b is not None:
                return b.decode()[:-1]
            #return self.serPort.read_until( b'\0' ).decode()[:-1]
        
        except Exception as e:
            print(e)

    def commandlineprocessor( self, line, filespec=None, comment=None ):
            
        if line is None:
            return

        print( "bk1688b commandlineprocessor:", line, filespec )

        for command in line.split(';'):
            
            command = command.strip()

            if command.startswith( 'set volt' ):
                try:
                    v = float( command.split()[2] )
                except Exception as e:
                    print( command, e )
                    return False

                return self.setvolts(v)
            
            elif command.startswith( 'increment volt' ):
                try:
                    v = float( command.split()[2] )
                except Exception as e:
                    print( command, e )
                    return False

                return self.incrementvolts(v)
            
            elif command.startswith( 'conditional increment volt' ):
                try:
                    v = float( command.split()[2] )
                    T = float( command.split()[3] )
                    Target = float( command.split()[4] )
                    Tolerance = float( command.split()[5])
                except Exception as e:
                    print( command, e )
                    print("conditional increment volt dt Tnow Target Tolerance")
                    return False

                if T > Target+Tolerance:
                    return self.incrementvolts(v)
                
                if T < Target-Tolerance:
                    return self.incrementvolts(-v)

                return None
            
            elif command.startswith( 'set current' ):
                try:
                    c = float( command.split()[2] )
                except Exception as e:
                    print( command, e )
                    return False

                return self.setcurrent(c)
            
            elif command.startswith( 'list' ):
                
                return self.list()
            
            elif command.startswith( 'on' ):
                
                return self.seton()
            
            elif command.startswith( 'off' ):
                
                return self.setoff()

            else:
                print( command, 'not recognized' )
                return False
        
# =======================================================================================

if __name__ == "__main__":

    import argparse

    parser = argparse.ArgumentParser(description='BK188B' )
    
    parser.add_argument( 'device', nargs='?', default='/dev/ttyUSB0' )

    parser.add_argument( '--increment', type=float )

    parser.add_argument( '--voltage', '--volts', type=float )

    parser.add_argument( '--current', type=float )

    onoffgroup = parser.add_mutually_exclusive_group()
    onoffgroup.add_argument( '--on', action = 'store_true' )
    onoffgroup.add_argument( '--off', action = 'store_true' )
    
    parser.add_argument( '--list', action = 'store_true' )

    parser.add_argument( '--cli', action = 'store_true' )
    
    args = parser.parse_args()

    bk1688b = BK1688BDevice( args.device )

    if args.on:
        bk1688b.seton()
        
    if args.off:
        bk1688b.setoff()
        
    if args.current is not None:
        bk1688b.setcurrent( args.current )

    if args.increment is not None:
        bk1688b.incrementvolts( args.increment )
        
    if args.voltage is not None:
        bk1688b.setvolts( args.voltage )

    if args.list:
        bk1688b.list()

    if args.cli:
        while True:
            command = input( 'bk188b>' )
            if command is None:
                break
            
            command = command.lower()
            if command.split()[0] in [ 'exit', 'quit', 'q' ]:
                break

            bk1688b.commandlineprocessor( command )
