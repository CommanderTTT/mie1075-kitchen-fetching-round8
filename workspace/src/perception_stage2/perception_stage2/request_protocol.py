"""Explicit detector selection for the opt-in staged kitchen route."""
import json
from .kitchen_registry import OBJECTS

def parse_request(text,configured_method):
    if configured_method!='staged_yolo_classical':
        if text.lstrip().startswith('{'):
            value=json.loads(text)
            if not isinstance(value,dict) or set(value)-{'class','route','request_id'} or value.get('class') not in OBJECTS or value.get('route')!=configured_method or not isinstance(value.get('request_id',''),str):raise ValueError('INVALID_EXPLICIT_REQUEST')
            return value['class'],configured_method,value.get('request_id','')
        return text,configured_method,''
    if text.lstrip().startswith('{'):
        value=json.loads(text)
        if not isinstance(value,dict) or set(value)-{'class','route','request_id'}:raise ValueError('INVALID_STAGED_REQUEST')
        cls=value.get('class');route=value.get('route');identifier=value.get('request_id','')
        if cls not in OBJECTS or route not in ('baseline','yolo11') or not isinstance(identifier,str):raise ValueError('INVALID_STAGED_REQUEST')
        return cls,route,identifier
    if text not in OBJECTS:raise ValueError('UNSUPPORTED_CLASS')
    return text,'yolo11',''
