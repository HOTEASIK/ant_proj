#!/bin/bash
# 통로 가운데(-4.0, -3.5)에 지도에 없는 0.4 m 상자를 놓는다. 양옆 틈은 각각 약 0.8 m.
source "$(dirname "$0")/env.sh"
gz service -s /world/warehouse/create --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 3000 --req 'sdf: "<sdf version=\"1.9\"><model name=\"test_box\"><static>true</static><pose>-4.0 -3.5 0.3 0 0 0</pose><link name=\"l\"><collision name=\"c\"><geometry><box><size>0.4 0.4 0.6</size></box></geometry></collision><visual name=\"v\"><geometry><box><size>0.4 0.4 0.6</size></box></geometry></visual></link></model></sdf>"'
