"""
Simple Thread Wrapper
=====================
This module provides a simple threading wrapper for running functions repeatedly
with graceful shutdown support.
"""

import threading
import time


class SimpleThread(threading.Thread):
    """
    A thread wrapper that repeatedly executes a target function until stopped.
    
    This class simplifies creating background threads that need to:
    - Run a function repeatedly in a loop
    - Be stoppable from the main thread
    - Optionally sleep between iterations
    
    Attributes:
        _stop_event (threading.Event): Internal event for thread termination
        target1 (callable): The function to execute repeatedly
        sleep (float): Optional sleep duration (in seconds) between iterations
    """
    
    def __init__(self, target1, sleep=None):
        """
        Initialize the thread.
        
        Args:
            target1 (callable): The function to call repeatedly
            sleep (float, optional): Time to sleep between function calls (in seconds).
                                    If None, no sleep occurs between iterations.
        """
        super().__init__()
        self._stop_event = threading.Event()
        self.target1 = target1
        self.sleep = sleep

    def stop(self):
        """
        Signal the thread to stop execution.
        
        This sets the stop event, causing the run loop to exit.
        The thread will finish its current iteration before stopping.
        """
        self._stop_event.set()

    def run(self):
        """
        Main thread loop that executes the target function repeatedly.
        
        The loop continues until stop() is called. If a sleep duration
        was specified, the thread sleeps between iterations.
        
        This method is called automatically when the thread is started
        using thread.start().
        """
        while not self._stop_event.is_set():
            # Execute the target function
            self.target1()
            
            # Sleep if specified
            if self.sleep:
                time.sleep(self.sleep)
