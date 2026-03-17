#!/bin/bash

# Script to control the erasing task

# Global variable for robot IP
IP='172.16.0.10'
POSITIONS_FILE='joints_recording.txt'


# ROS sourcing
source /opt/ros/humble/setup.bash
source install/setup.bash

echo "Is the robot homed? If 'no', the robot will move! (yes/no)"
read -r response

if [[ "$response" =~ ^[Yy]([Ee][Ss])?$ ]]; then
    echo "Robot is homed. Proceeding..."
    echo "Do you want to teach or execute? (teach/execute)"
    read -r mode
    
    if [[ "$mode" =~ ^[Tt]([Ee][Aa][Cc][Hh])?$ ]]; then
        # Check if positions.txt exists and rename it with a timestamp
        if [ -f "positions.txt" ]; then
            timestamp=$(date +"%Y-%m-%d_%H-%M-%S")
            # Extract filename without extension and the extension separately
            filename="${POSITIONS_FILE%.*}"
            extension="${POSITIONS_FILE##*.}"
            
            # Rename to filename_timestamp.extension
            mv "$POSITIONS_FILE" "${filename}_$timestamp.$extension"
            echo "Existing '$POSITIONS_FILE' found. Renamed to '${filename}_$timestamp.$extension'."
        fi
        echo "Starting teach mode..."
        echo "Is the tool removed? If 'no', the gripper will open! (yes/no)"
        read -r tool_removed
        
        if [[ "$tool_removed" =~ ^[Yy]([Ee][Ss])?$ ]]; then
            echo "Tool removed confirmed. Continuing with teach mode..."
            ros2 launch franka_bringup example.launch.py controller_name:=impl_group1_erasing_teach robot_ip:="$IP" arm_id:='fr3'
            exit 0
        else
            ./build/libfranka/examples/grasp_object 172.16.0.10 0 0.06
            echo "Please remove the tool"
            echo "Is the tool removed now? (yes/no)"
            read -r tool_removed_2
        
            if [[ "$tool_removed_2" =~ ^[Yy]([Ee][Ss])?$ ]]; then
                echo "Tool removed confirmed. Continuing with teach mode..."
                ros2 launch franka_bringup example.launch.py controller_name:=impl_group1_erasing_teach robot_ip:="$IP" arm_id:='fr3'
                exit 0
            else
                echo "Aborting. Please remove the tool and try again."
                exit 1
            fi
        fi
    elif [[ "$mode" =~ ^[Ee]([Xx][Ee][Cc][Uu][Tt][Ee])?$ ]]; then
        echo "Starting execute mode..."
        # Check if the positions file exists before starting execute mode
        if [ ! -f "$POSITIONS_FILE" ]; then
            echo "Error: File '$POSITIONS_FILE' does not exist."
            echo "Please run 'teach' mode first to generate the positions file."
            exit 1
        fi
        echo "Is the tool installed? If 'yes', the robot will move! If 'no' the gripper will open! (yes/no)"
        read -r tool_installed
        
        if [[ "$tool_installed" =~ ^[Yy]([Ee][Ss])?$ ]]; then
            echo "Tool installed confirmed. Continuing with execute mode..."
            ros2 launch franka_bringup example.launch.py controller_name:=impl_group1_erasing_exec robot_ip:="$IP" arm_id:='fr3'
            exit 0
        else
            echo "Please install the tool"
            ./build/libfranka/examples/grasp_object 172.16.0.10 0 0.06
            echo "Is the tool installed? so it can close. If 'yes', the gripper will close. Finger Away! (yes/no)"
            read -r tool_placed
            if [[ "$tool_placed" =~ ^[Yy]([Ee][Ss])?$ ]]; then
                echo "Tool installed confirmed. Continuing with execute mode..."
                ./build/libfranka/examples/grasp_object 172.16.0.10 0 0.006
                exit 0
            else          
                echo "Aborting. Please try again."            
                exit 1
            fi
        fi
    else
        echo "Invalid mode. Please answer 'teach' or 'execute'."
        exit 1
    fi
    exit 0
elif [[ "$response" =~ ^[Nn]([Oo])?$ ]]; then
    echo "Robot is NOT homed. Running homing procedure. Please restart this script after homing is complete."
    ros2 launch franka_bringup franka.launch.py controller_name:=move_to_start_example_controller robot_ip:="$IP" arm_id:='fr3'
    exit 0
else
    echo "Invalid response. Please answer 'yes' or 'no'."
    exit 1
fi
