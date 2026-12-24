# Type help("robodk.robolink") or help("robodk.robomath") for more information
# Press F5 to run the script
# Documentation: https://robodk.com/doc/en/RoboDK-API.html
# Reference:     https://robodk.com/doc/en/PythonAPI/robodk.html
# Note: It is not required to keep a copy of this file, your Python script is saved with your RDK project

# You can also use the new version of the API:
from robodk import robolink    # RoboDK API
from robodk import robomath    # Robot toolbox
RDK = robolink.Robolink()

# Forward and backwards compatible use of the RoboDK API:
# Remove these 2 lines to follow python programming guidelines
from robodk import *      # RoboDK API
from robolink import *    # Robot toolbox
# Link to RoboDK
# RDK = Robolink()
# This macro allows simulating a spray gun
# It is possible to call SprayOn(1) to simulate turning the Spray gun ON or GunOn(0) to stop simulating the gun
# Calling SprayOn(-1) clears all displayed data
# The macro will output spray gun statistics

# For more information visit:
# http://www.robodk.com/doc/PythonAPI/robolink.html

# Define the default action (0 to deactivate, +1 to activate, -1 to clear any spray gun simulation)
# Setting it to None will display a message
ACTION = None


# quit if we are not in simulation mode
if RDK.RunMode() != robolink.RUNMODE_SIMULATE:
    quit()

# Get any previously added spray gun simulations and display statistics (spray on the part vs spray falling out of the part)
info, data = RDK.Spray_GetStats()
if data.size(1) > 0:
    print("Spray gun statistics:")
    print(info)
    print(data.tr())
    # # Diplay statistics
    # RDK.ShowMessage("Material used: %.1f%%
    # Material waisted: %.1f%%
    # Total particles: %.1f" % (data[1,0],data[2,0],data[3,0]), True)
    # # Clear previous spray
    # RDK.Spray_Clear() 

# Check if we are running this program inside another program and passing arguments
import sys
if len(sys.argv) > 1:
    ACTION = int(sys.argv[1])

# If the default ACTION is None, display a message to activate/deactivate the spray gun
if ACTION is None:
    print('Note: This macro can be called as GunOn(1) or GunOn(0)')
    entry = mbox('Turn gun ON or OFF', ('On', '1'), ('Off', '0'))
    if not entry:
        quit()
    ACTION = int(entry)    

if ACTION == 0:
    # Turn the gun off
    RDK.Spray_SetState(robolink.SPRAY_OFF)
    
if ACTION < 0:
    # Clear all spray simulations
    RDK.Spray_Clear()
    
elif ACTION > 0:
    # Create a new spray gun object in RoboDK
    # by using RDK.Spray_Add(tool, object, options_command, volume, geometry)
    # tool: tool item (TCP) to use
    # object: object to project the particles
    # options_command (optional): string to specify options. Example:
    #     STEP=AxB: Defines the grid to be projected 1x1 means only one line of particle projection (for example, for welding)
    #     PARTICLE: Defines the shape and size of particle (sphere or particle), unless a specific geometry is provided:
    #       a- SPHERE(radius, facets)
    #       b- SPHERE(radius, facets, scalex, scaley, scalez)
    #       b- CUBE(sizex, sizey, sizez)
    #     RAND=factor: Defines a random factor factor 0 means that the particles are not deposited randomly
    #     ELLYPSE: defines the volume as an ellypse (default)
    #     RECTANGLE: defines the volume as a rectangle
    #     PROJECT: project the particles to the surface (default) (for welding, painting or scanning)
    #     NO_PROJECT: does not project the particles to the surface (for example, for 3D printing)
    #
    # volume (optional): Matrix of parameters defining the volume of the spray gun
    # geometry (optional): Matrix of vertices defining the triangles.

    
    tool = 0    # auto detect active tool
    frame = RDK.Item("workpiece frame", robolink.ITEM_TYPE_FRAME)
    plates = [
        part for part in frame.Childs()
        if part.Type() == robolink.ITEM_TYPE_OBJECT
        and "plate" in part.Name().lower()
        and part.Visible()
    ]
    if len(plates) != 1:
        raise RuntimeError("Show only the plate you want to paint.")
    obj = plates[0]
    # We can specify a given tool object and/or object
    #robot = RDK.Item("ABB IRB 2600-12/1.85", robolink.ITEM_TYPE_ROBOT)
    #tools = robot.Childs()
    #if len(tools) > 0:
    #    tool = tools[0]
    #obj = RDK.Item('object', robolink.ITEM_TYPE_OBJECT)

    options_command = "ELLYPSE PROJECT PARTICLE=SPHERE(4,8,1,1,0.5) STEP=8x8 RAND=2" # simulate 
    #options_command = "PARTICLE=CUBE(10,10,2) STEP=8x8"
    #options_command = "PARTICLE=SPHERE(4,8) STEP=8x8"
    #options_command = "PARTICLE=SPHERE(4,8,1,1,0.1) STEP=8x8 RAND=3"

    # Example commands for welding:
    # options_command = "PROJECT PARTICLE=SPHERE(4,8)"
    # options_command = PARTICLE=SPHERE(4,8) STEP=1x0   
    

    # define the ellypse volume as p0, pA, pB, colorRGBA (close and far), in mm
    # coordinates must be provided with respect to the TCP
    close_p0 = [   0,   0, -200] # xyz in mm
    close_pA = [   5,   0, -200] # xyz in mm
    close_pB = [   0,  10, -200] # xyz in mm
    close_color = [ 1, 0, 0, 1]  # RGBA (0-1)
    
    far_p0   = [   0,   0,  50] # xyz in mm
    far_pA   = [  60,   0,  50] # xyz in mm
    far_pB   = [   0, 120,  50] # xyz in mm
    far_color   = [ 0, 0, 1, 0.2]  # RGBA (0-1)
    spray_scale = 1.00
    close_pA[0] *= spray_scale
    close_pB[1] *= spray_scale
    far_pA[0] *= spray_scale
    far_pB[1] *= spray_scale
    close_param = close_p0 + close_pA + close_pB + close_color
    far_param = far_p0 + far_pA + far_pB + far_color    
    volume = robomath.Mat([close_param, far_param]).tr()
    RDK.Spray_Add(tool, obj, options_command, volume)
    RDK.Spray_SetState(robolink.SPRAY_ON)


    # Another example with a varying rectancular shape
    # define the rectangular volume as p0, pA, pB, colorRGBA (close and far)
    # close_param = [-90,-117,  0,  90,-117,0,   -90,117,  0,       0.2,0.2,1,.1]
    # far_param   = [-175,-190,200, 175,-190,200,   -175,190,200,   0.5,0,0,.9]
    # volume = robomath.Mat([close_param, far_param])
    # RDK.Spray_Add(tool, obj, "RECTANGLE PARTICLE=SPHERE(2,5) STEP=15x15 RAND=3", volume.tr())
    # RDK.Spray_SetState(robolink.SPRAY_ON)

    # Optional: define geometry as a list of triangles with normals (instead of a scaled cube or a sphere)
    # geom = robomath.Mat([[0,0,0,   0,0,1], [5,0,0,   0,0,1], [0,5,0,   0,0,1]])
    # RDK.Spray_Add(tool, obj, "STEP=8x8 RANDX=3", volume.tr(), geom.tr())
    # RDK.Spray_SetState(robolink.SPRAY_ON)
    



