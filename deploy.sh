#!/bin/bash
# Script to run before using clamour on a deployment (non-coding) node 
# Clears any previous modifications 
# Pulls the latest data
# Sources the venv
# Displays the current branch 

# Switches to the clamour folder so relative paths work 
echo "0. Making sure we are at clamour/" 
cd "$(dirname "${BASH_SOURCE[0]}")" || exit 1
# Doing the stuff 
echo "1. Clearing uncommited modifs" 
git reset --hard 
echo "2. Pulling from the repo" 
git pull
echo "3. Activating the venv" 
source venv/bin/activate
echo "4. CURRENT BRANCH(ES):" 
git branch
echo "5. Done! Remember to verify config.py!" 