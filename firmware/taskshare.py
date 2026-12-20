"""
Title: taskshare 
Last Updated: 11/4
By: Deja Jones
Purpose: 
    Pass information from one file to another
Update:
    Optimizing/simplifying, adding comments, and replacing any LLM.
    - A Added comments for organization and improved readability 
"""

# IMPORTS
from array import array    # Fixed-type storage
 
 
class Share:
    def __init__(self, type_code, name=None):
        self.name = name    # Name for debugging purposes
        self._v = array(type_code, [0])    # Holds one value, starts at 0
 
    # Write a new value
    def put(self, value):
        self._v[0] = value
 
    # Read the current value
    def get(self):
        return self._v[0]
 
 
class Queue:
    def __init__(self, type_code, size, name=None):
        self.name = name    # Name used in error messages for debugging
        self._size = size    # Max number of items
        self._buf = array(type_code, [0] * size)    # Makes an array from a list of a shared "size" and fills with zeros 
        self._head = 0      # Next slot to write in is slot 0  
        self._tail = 0      # Next slot to read is slot 0
        self._count = 0    # Start count from 0
 
    # Add an item to the end
    def put(self, item):
        # If there's no room left let the user know
        if self._count >= self._size:    
            raise IndexError("Queue full: " + str(self.name))
        self._buf[self._head] = item    # Store the item
        self._head = (self._head + 1) % self._size    # Move the write position forward and wrap to 0 at the end
        self._count += 1    # Increase count by 1
 
    # Remove and return the oldest item
    def get(self):
        if self._count == 0:
            raise IndexError("Queue empty: " + str(self.name))
        item = self._buf[self._tail]    # Read the oldest item
        self._tail = (self._tail + 1) % self._size
        self._count -= 1    # Decrease count by 1
        return item
 
    # Return True if at least one item is stored
    def any(self):
        return self._count > 0
 
    # Return True if nothing is stored
    def empty(self):
        return self._count == 0
 
    # Return True if the next put() would fail
    def full(self):
        return self._count >= self._size
 
    # Return the number of items stored
    def num_in(self):
        return self._count
 
    # Clear all items
    def clear(self):
        self._head = 0
        self._tail = 0
        self._count = 0
 