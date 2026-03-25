#!/bin/bash

cd ~/ardupilot
./waf copter

sim_vehicle.py -v ArduCopter --console --map
