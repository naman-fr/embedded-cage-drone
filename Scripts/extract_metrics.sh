#!/bin/bash

grep -o "dt:[0-9.]*" control_loop_log.txt | sed 's/dt://' > dt_values.txt

awk '{sum+=$1} END {print "Mean dt =",sum/NR}' dt_values.txt
awk '{sum+=$1;sumsq+=$1*$1} END {print "StdDev =",sqrt(sumsq/NR-(sum/NR)^2)}' dt_values.txt
