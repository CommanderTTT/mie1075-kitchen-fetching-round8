"""Single project-owned registry for new rigid kitchen targets; legacy unchanged."""
import json
from pathlib import Path
REGISTRY=json.loads(Path(__file__).with_name('kitchen_objects.json').read_text())
OBJECTS=REGISTRY['objects']

def object_spec(name):
    if name not in OBJECTS:raise ValueError('UNSUPPORTED_KITCHEN_CLASS')
    return OBJECTS[name]
