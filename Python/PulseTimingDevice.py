#!/usr/bin/python

"""
Pulse_Timing_Generator_Controller.py

Mitchell C. Nelson (c) 2025

September 25, 2025

"""

__author__    = "Mitchell C. Nelson, PhD"
__copyright__ = "Copyright 2025, Mitchell C, Nelson"
__version__   = "0.1"
__email__     = "drmcnelson@gmail.com"
__status__    = "alpha testing"

versionstring = 'Pulse Timing Generator - version %s %s M C Nelson, PhD, (c) 20225'%(__version__,__status__)

from itertools import count

import sys
import time
import select

import os
import operator

import signal
import atexit

#from timeit import default_timer as timer

import platform

import serial

from datetime import datetime
from time import sleep, time, process_time, thread_time

# ----------------------------------------------------------

def lineno():
    return inspect.currentframe().f_back.f_lineno

def errorprint(*s): 
    print(*s, file = sys.stderr) 

def input_ready():
    return (sys.stdin in select.select([sys.stdin], [], [], 0)[0])

def key_in_list( ls, key, mapf=str ):
    try:
        idx = ls.index(key)
        return mapf( ls[idx+1] )
    except:
        return None


# ======================================================================================================================
# This is the class for the instrument

class PULSETIMINGDEVICE:

    _ids = count(0)
    
    def __init__( self, portspec, readtimeout=1., writetimeout=1., debug=False ):

        # ------------------------------------------------------------------
        self.ser = serial.Serial( portspec, timeout=readtimeout, write_timeout=writetimeout )

        self.instance = next( self._ids )
        
        self.name= portspec
                
        # --------------------------------
        self.filesuffix = ".tpg"

        # ---------------------------------

        self.debug = debug
        
        # ---------------------------------
        # First, stop
        buffer = self.rawcommand( 'stop' )
        if buffer is not None:
            print( buffer )
        
        # ---------------------------------
        # Query for Version
        print( "querying for version" )
        buffer = self.rawcommand( 'version' )
        if buffer is not None:
            if type(buffer) is list:
                print("buffer is list")
                for b in buffer:
                    b = b.strip()
                    if b != 'version':
                        self.version = b
                        print( 'version found', self.version )
                        break
                    print(b)
            print( 'version: ', buffer )
        
        # ---------------------------------
        # Query for the configuration
        buffer = self.rawcommand( 'configuration' )
        if buffer is None:
            raise ValueError( "configuration, not found in response" )
        print( buffer )
        
        if type(buffer) is list:
            if buffer[-1].startswith("Ack:"):
                buffer = buffer[1]
            else:
                buffer = buffer[-1]
            buffer = buffer.strip()
        print( 'configuration buffer:', buffer )

    # ===========================================
    def write_( self, buffer ):
        self.ser.write( buffer.encode() )

    def write(self,command):
        print( "sending", command )
        self.write_( command + '\n' )
        
    def read(self):
        response = []
        while True:
            try:
                buffer = self.ser.read_until( )
                buffer = buffer.decode()[:-1]
                print( "rcvd: ", buffer )
            except Exception as e:
                print( "rawread", e )
                break            
            if buffer.startswith( "DONE" ):
                break
            response.append( buffer )            
        return response
        
    def rawcommand( self, command, key=None ):

        print( "sending", command )
        self.write( command + '\n' )

        response = []
        while True:
            try:
                buffer = self.ser.read_until( )
                buffer = buffer.decode()[:-1]
                print( "rcvd: ", buffer )
            except Exception as e:
                print( "rawread", e )
                break            
            if buffer.startswith( "DONE" ):
                break
            response.append( buffer )

        if key is not None:
            print( 'rawcommand scanning response for ', key )
            # return the selected line or None
            candidate = None
            for s in response:
                print( 'rawcommand line:', s )
                if s.startswith( key ):
                    candidate = s
            if candidate is not None:
                return candidate
            print( key, ' not found in response', response )
            return None
            
        return response

    # ===========================================
    def exit( self, ignored=None ):
        print( self.name + ' exit()' )
        self.write( 'stop\n' )


    # ===========================================
    def commandlineprocessor( self, line):

        if not line or not len(line):
            return True
                
        if line in [ 'h', 'help' ]:
            
            self.write( 'help\n' )           
            response = self.read()
            for r in response:
                r = r.rstrip()
                if r[0] == '#':
                    r = r[1:]
                print(r)

            print( "  " )
            print( "Commands implemented in the CLI/host computer:" )
            print( "   h|help                      - produces this help text" )
            print( "" )
            print( "   Pass command to operation system shell" )
            print( "     !command                  - execute shell command" )
            print( "" )
            print( "   Pass instruction to python intepretor" )
            print( "     a = 3                     - '=' causes evaluation as python" )
            print( "     = python statement        -  pass to python interprator" )
            print( "      these commands have access to local() and class name spaces" )
            print( "" )
            print( "   Execute commands from text file, parameters appear as a list, batchpars" )
            print( "" )
            print( "     @filespec [parameter list] - read and execute commands from a file" )
            print( "" )
            print( "     Example" )
            print( "" )
            print( "       @testscrpt 1 2" )
            print( "" )
            print( "       testscript:" )
            print( "         =print(batchpars)" )
            print( "" )
            print( "       output:")
            print("           [\'testscript\', \'1\', \'2\']" )
            print( "" )
            print( "   Loops and string substitution, by example" )
            print( "" )
            print( "     for a_ in [0,.1,.2]: @testscript \"%.2f\"%(a_)")
            print( "     for a_ in [0,.1,.2]: for b_ in [ .3,.4,.5]: @testscript \"%.2f\"%(a_) \"%.2f\"%(b_)")
            print( "" )
            print( "      testscript:" )
            print( "         =print(batchpars)" )
            print( "" )
            print( "       output:")
            print("           [\'testscript\', \'0.00\', \'0.30\']" )
            print("           [\'testscript\', \'0.00\', \'0.40\']" )
            print( "          etc" )
            print( "" )
            print( "   q[uit]                      - exit the cli program" )
            print( "" )
            
        elif line.startswith( '#' ):
            #print( "rcvd comment line" )
            print( line )

        elif line.startswith('@'):

            print("")
            print(line)
            
            exec( "batchpars = "+str(line[1:].strip().split()), globals())
            
            batchfile = line[1:].strip().split()[0]

            try:
                with open( batchfile, 'r' ) as f:
                    script = f.readlines()
            except Exception as e:
                print(e)
                return False

            for line in script:
                line = line.strip()
                status = True

                print(batchfile, "=>", line)
                
                for line_ in line.split(';'):

                    if not line_.startswith("wait") and \
                       not line_.startswith("stop") and \
                       not line_.startswith("clear") and \
                       not line_.startswith("toggle") and \
                       not line_.startswith("set ") and \
                       self.busyflag.value:
                        print("device is busy, need to wait, clear or stop first")
                        status = False
                        break
                    
                    if not self.commandlineprocessor( line_, fileprefix ):
                        status = False
                        print( "command failed:", line_ )
                        break
                    
                    if self.debug:
                        print( "command finished:", line_ )
                    
                if not status:
                    break
                
            if self.debug:
                print("completed",batchfile)

        elif line.startswith('!'):
            result = os.popen( line[1:] ).read()
            if result:
                print( result )

        elif '=' in line:

            if line == '=':
                for key, val in globals().items():
                    print( "global ", key, val )
                for key, val in locals().items():
                    print( "local ",key, val )

            elif line.startswith( '=' ):
                try:
                    exec( line[1:].strip(), self.__dict__, globals() )
                except Exception as e:
                    print( e )
                    return False
                
            else:
                try:
                    exec( line, self.__dict__, globals() )
                except Exception as e:
                    print( e )
                    return False

        elif line.startswith('for') and not line.startswith("format"):

            print("")
            print(line)
            
            try:
                loopspec, line_ = line.split(':',maxsplit=1)
            except Exception as e:
                print( "ptgdevice cli line:", line )                
                print( "ptgdevice cli: parse error", e )
                return False
            
            parts = list( split_bracketed( loopspec ) )
            if len( parts ) != 4 or parts[2] != 'in':
                print(  'loopspec not valid', loopspec )
                return False

            exec( "loopvalues = list(" + parts[3] + ")", self.__dict__, globals() )
            print( loopvalues )

            for v in loopvalues:

                exec( parts[1] + " = " + str(v), self.__dict__, globals() )

                for line__ in line_.split(';'):

                    line__ = line__.strip()
                    
                    if line__.startswith( '"' ):
                        exec( "line___ = " + line__, self.__dict__, globals() )
                        if self.debug:
                            print( "command:", line___ )
                        if not self.commandlineprocessor( line___, fileprefix ):
                            return False                   
                    else:
                        if self.debug:
                            print( "command:", line__ )
                        if not self.commandlineprocessor( line__, fileprefix ):
                            return False

            
        elif line is not None and len(line) > 0:

            self.write( line + '\n' )
            
            response = self.read()
            for line in response:
                print( 'response: ', line )
                
        return True
        
        
    def commandloop( self, name="SerialMonitor"):
        
        while True:

            line = input( name + ':' )

            if line.lower() in ['exit', 'quit', 'q' ]:
                break
                        
            self.commandlineprocessor( line)

        return
                    
# =========================================================================================================

if __name__ == "__main__":

    import argparse

    try:
        import readline
    except:
        pass

    import atexit
    import signal
    
    if platform.system() == 'Linux':
        ser0_default = '/dev/ttyACM0'
        ser1_default = '/dev/ttyACM1'
    elif platform.system() == 'Windows':
        ser0_default = 'COM1:'
        ser1_default = 'COM2:'

    # ---------------------------------------------------------
    def SignalHandler(signal, frame):
        print('Ctrl-C')
        print('Exit')
        sys.exit(0)
    
    # ---------------------------------------------------------
    class ExplicitDefaultsHelpFormatter(argparse.ArgumentDefaultsHelpFormatter):
        def _get_help_string(self, action):
            if action.default in (None, False):
                return action.help
            return super()._get_help_string(action)
    
    parser = argparse.ArgumentParser( description='Pulse Timing Generator/Cli',
                                      formatter_class=ExplicitDefaultsHelpFormatter )

    parser.add_argument( 'ports', default=[ser0_default], nargs='*',
                         help = 'one or more serial or com ports,' +
                         ' the first is the control port, others are readonly' )

    parser.add_argument( '--historyfile', default = 'ptgdevice.history', help='history file for the command line interface' )
    parser.add_argument( '--nohistoryfile' )
    
    parser.add_argument( '--debug', action = 'store_true' )
    
    args = parser.parse_args()

    # ---------------------------------------------------------
    serialdevice = PULSETIMINGDEVICE( args.ports[0], debug=args.debug )
    
    # ---------------------------------------------------------
    if not args.nohistoryfile:
        try:
            readline.read_history_file(args.historyfile)
        except Exception as e:
            print('historyfile: ', e)
            print('continuing')
            
        atexit.register(readline.write_history_file, args.historyfile)

    signal.signal(signal.SIGINT, SignalHandler)
    
    # ---------------------------------------------------------

    serialdevice.commandloop( name="Pulse Timing Generator" )

    exit(0)
