import jsbsim
import numpy as np
import matplotlib.pyplot as plt
import math

from pathlib import Path

BASE_DIR = Path(__file__).resolve().parent

#fdm = jsbsim.FGFDMExec(None)
fdm = jsbsim.FGFDMExec(str(BASE_DIR))

fdm.set_aircraft_path('aircraft')
fdm.set_engine_path('engine')
fdm.set_systems_path('systems')
ok = fdm.load_model('A320')

#fdm.set_output_directive('out_dir.xml')             
fdm.load_ic('init_cruise.xml', False)  

fdm.set_debug_level(0)                 
fdm['ic/h-sl-ft'] = 3000
fdm['ic/vc-kts']  = 100
fdm['ic/gamma-deg'] = 0

fdm.run_ic()                      
while fdm.get_sim_time() < 10:
    fdm.run()     
                
print(fdm['aero/alpha-deg'], fdm['position/h-sl-ft'])