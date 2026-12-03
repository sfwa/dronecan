#
# pydronecan-compatible DSDL API on sfwa-dronecan's DSDL frontend.  MIT licence.
#
"""
DSDL types with pydronecan's classes and attributes.  Definitions are parsed by sfwa-dronecan's
frontend (nothing in a DSDL file is evaluated as code) and presented as pydronecan's
CompoundType, PrimitiveType, ArrayType and VoidType objects.
"""

from .parser import Parser, parse_namespaces, \
    Type, PrimitiveType, ArrayType, CompoundType, VoidType, \
    Attribute, Field, Constant

from .common import DsdlException, crc16_from_bytes

__all__ = ['Parser', 'parse_namespaces',
           'Type', 'PrimitiveType', 'ArrayType', 'CompoundType', 'VoidType',
           'Attribute', 'Field', 'Constant',
           'DsdlException', 'crc16_from_bytes']
