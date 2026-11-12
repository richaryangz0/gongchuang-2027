"""Explicit IDispatch adapter for this SW2024 installation (missing type info).

Use documented method names; no UI automation or security settings changes.
All native SOLIDWORKS API geometry units are SI metres/radians.
"""
import pythoncom
import win32com.client


def dispatch(obj):
    return getattr(obj, '_oleobj_', obj)


def call(obj, name, *args):
    obj = dispatch(obj)
    return obj.Invoke(obj.GetIDsOfNames(name), 0, pythoncom.DISPATCH_METHOD, True, *args)


def get(obj, name):
    obj = dispatch(obj)
    return obj.Invoke(obj.GetIDsOfNames(name), 0, pythoncom.DISPATCH_PROPERTYGET, True)


def put(obj, name, value):
    obj = dispatch(obj)
    return obj.Invoke(obj.GetIDsOfNames(name), 0, pythoncom.DISPATCH_PROPERTYPUT, False, value)


def connect():
    return win32com.client.GetActiveObject('SldWorks.Application')


def byref_int(value=0):
    return win32com.client.VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, value)
