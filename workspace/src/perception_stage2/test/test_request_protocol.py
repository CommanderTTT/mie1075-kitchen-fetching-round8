import json
import pytest
from perception_stage2.request_protocol import parse_request

def test_legacy_request_unchanged():
 assert parse_request('yellow_cylinder','baseline')==('yellow_cylinder','baseline','')

def test_staged_routes_are_explicit_and_identified():
 assert parse_request(json.dumps({'class':'mustard_bottle','route':'baseline','request_id':'x'}),'staged_yolo_classical')==('mustard_bottle','baseline','x')
 assert parse_request('salt_jar','staged_yolo_classical')==('salt_jar','yolo11','')

@pytest.mark.parametrize('payload',[{'class':'blue_box','route':'baseline'},{'class':'salt_jar','route':'force'},{'class':'salt_jar','route':'baseline','position':[1,2,3]}])
def test_no_unknown_routes_or_pose_inputs(payload):
 with pytest.raises(ValueError):parse_request(json.dumps(payload),'staged_yolo_classical')
