import logging
from utils import config


import os

# Ensure log directory exists
if not os.path.exists(config.LOG_DIR):
    os.makedirs(config.LOG_DIR)

# config logging
logging.basicConfig(filename=os.path.join(config.LOG_DIR, 'running_log.log'),
                    filemode='w',  # there are two modes: 'a' and 'w'
                    format='%(levelname)s - %(message)s',
                    level=config.LOGGING_LEVEL
                    )

logger = logging.getLogger()