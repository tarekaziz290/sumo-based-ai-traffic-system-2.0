@echo off
REM Generate SUMO network from XML files
cd sumo_network
netconvert -n intersection.nod.xml -e intersection.edg.xml -x intersection.con.xml -o intersection.net.xml
if %ERRORLEVEL% EQU 0 (
    echo Network generated successfully!
    echo You can now run: python run_sumo_simulation.py
) else (
    echo Error generating network. Check SUMO installation.
)
cd ..

