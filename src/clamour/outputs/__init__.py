from .base_controller import BaseController
from .console import ConsoleController
from .dynamic import DynamicController
from ..config import OUTPUTS

OUTPUT_CONTROLLERS:list[BaseController] = [] 
for output in OUTPUTS: 
    # assert in config already checked the name validity 
    # so here we just associate the appropriate controller 
    if output=="console": 
        OUTPUT_CONTROLLERS.append(ConsoleController())
    elif output=="dynamic":
        OUTPUT_CONTROLLERS.append(DynamicController())
    