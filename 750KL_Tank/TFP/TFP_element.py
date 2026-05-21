import openseespy.opensees as ops

from Dimensions_and_nodes import *

#-------------------
#  Triple Friction Pendulum Isolator 
#------------------

L1, L2, L3 = 300.00, 2000.00, 2000.00      # effective radii (mm)
d1, d2, d3 = 110.00, 400.00, 400.00      # displacement limits (mm)
 
mu_outer = 0.1        # μ on outer surfaces 2 & 3 (higher, e.g. PTFE-stainless)
mu_inner = 0.02        # μ on inner surfaces 1 & 4 (lower)
 
# Coulomb friction models — one per interface
ops.frictionModel('Coulomb', 1, mu_outer)   # surface 2
ops.frictionModel('Coulomb', 2, mu_inner)   # inner surfaces 1 & 4
ops.frictionModel('Coulomb', 3, mu_outer)   # surface 3
 
# Support materials
ops.uniaxialMaterial('Elastic', 10, 1.0e10)   # vertMat (very stiff compression)
ops.uniaxialMaterial('Elastic', 11, 1.0e10)   # rotZ — rigid rotation about Z
ops.uniaxialMaterial('Elastic', 12, 1.0e10)   # rotX (unused in 2D, but required)
ops.uniaxialMaterial('Elastic', 13, 1.0e10)   # rotY (unused in 2D, but required)
 
# Bearing parameters common to all
uy   = 0.5         # 0.5 mm sliding threshold
kvt  = 1.0e6           # tension stiffness
tol  = 1.0e-6
W = (13715.3354/4) * 1000   # N
minFv=0.05*W
 
# Create one TFP element per column line

ops.element('TripleFrictionPendulum',
                1101,
                1, 101,          
                1, 2, 3,                   # frnTag1, 2, 3
                10,                        # vertMatTag
                11, 12, 13,                # rotZ, rotX, rotY
                L1, L2, L3,
                d1, d2, d3,
                W, uy, kvt, minFv, tol)

ops.element('TripleFrictionPendulum',
                2102,
                2, 102,         
                1, 2, 3,                   # frnTag1, 2, 3
                10,                        # vertMatTag
                11, 12, 13,                # rotZ, rotX, rotY
                L1, L2, L3,
                d1, d2, d3,
                W, uy, kvt, minFv, tol)

ops.element('TripleFrictionPendulum',
                3103,
                3, 103,          # iNode, jNode (coincident!)
                1, 2, 3,                   # frnTag1, 2, 3
                10,                        # vertMatTag
                11, 12, 13,                # rotZ, rotX, rotY
                L1, L2, L3,
                d1, d2, d3,
                W, uy, kvt, minFv, tol)
        
ops.element('TripleFrictionPendulum',
                4104,
                4, 104,         
                1, 2, 3,                   # frnTag1, 2, 3
                10,                        # vertMatTag
                11, 12, 13,                # rotZ, rotX, rotY
                L1, L2, L3,
                d1, d2, d3,
                W, uy, kvt, minFv, tol)

ops.element('TripleFrictionPendulum',
                5105,
                5, 105,         
                1, 2, 3,                   # frnTag1, 2, 3
                10,                        # vertMatTag
                11, 12, 13,                # rotZ, rotX, rotY
                L1, L2, L3,
                d1, d2, d3,
                W, uy, kvt, minFv, tol)

ops.element('TripleFrictionPendulum',
                6106,
                6, 106,         
                1, 2, 3,                   # frnTag1, 2, 3
                10,                        # vertMatTag
                11, 12, 13,                # rotZ, rotX, rotY
                L1, L2, L3,
                d1, d2, d3,
                W, uy, kvt, minFv, tol)

