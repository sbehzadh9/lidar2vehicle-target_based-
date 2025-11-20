#!/bin/bash

while true; do
    # Run the Python script
    python3 ./selecting_points.py

    # Ask the user if they want to run it again
    read -p "Do you want to run the script again? (y/n): " choice

    # If the user enters 'n' or 'N', break the loop and exit
    if [[ "$choice" == "n" || "$choice" == "N" ]]; then
        echo "Exiting..."
        break
    fi
done
