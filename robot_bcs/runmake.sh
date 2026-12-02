#!/bin/bash
catkin_make run_tests -j12 > /dev/null 2>&1
catkin_test_results build/test_results/
check=$?
echo $check