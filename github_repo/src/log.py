"""
Logging Configuration
=====================
This module sets up a comprehensive logging system with multiple handlers for
different log levels. Logs are written to both console and separate files.
"""

import logging
import os

# Ensure the logs directory exists
if not os.path.exists('logs'):
    os.makedirs('logs')

# Initialize the root logger for this application
logger = logging.getLogger(__name__)

# ============================================================================
# Console Handler - prints INFO and above to console
# ============================================================================
print_handler = logging.StreamHandler()
print_handler.setLevel(logging.INFO)
print_handler.setFormatter(logging.Formatter('%(asctime)s - [%(levelname)s] %(message)s'))

# ============================================================================
# File Handlers - separate files for each log level
# ============================================================================

# DEBUG: All debug-level messages (most verbose)
debug_handler = logging.FileHandler('logs/debug.log')
debug_handler.setLevel(logging.DEBUG)
debug_handler.setFormatter(logging.Formatter('%(asctime)s - [%(levelname)s] %(message)s'))

# INFO: Informational messages about program flow
info_handler = logging.FileHandler('logs/info.log')
info_handler.setLevel(logging.INFO)
info_handler.setFormatter(logging.Formatter('%(asctime)s - [%(levelname)s] %(message)s'))

# WARNING: Warning messages that don't stop execution
warning_handler = logging.FileHandler('logs/warning.log')
warning_handler.setLevel(logging.WARNING)
warning_handler.setFormatter(logging.Formatter('%(asctime)s - [%(levelname)s] %(message)s'))

# ERROR: Error messages that may cause failures
error_handler = logging.FileHandler('logs/error.log')
error_handler.setLevel(logging.ERROR)
error_handler.setFormatter(logging.Formatter('%(asctime)s - [%(levelname)s] %(message)s'))

# CRITICAL: Critical errors that may crash the program
critical_handler = logging.FileHandler('logs/critical.log')
critical_handler.setLevel(logging.CRITICAL)
critical_handler.setFormatter(logging.Formatter('%(asctime)s - [%(levelname)s] %(message)s'))

# ============================================================================
# Add all handlers to the logger
# ============================================================================
logger.addHandler(print_handler)
logger.addHandler(debug_handler)
logger.addHandler(info_handler)
logger.addHandler(warning_handler)
logger.addHandler(error_handler)
logger.addHandler(critical_handler)

# Set the logger level to DEBUG (most verbose) to capture all messages
# Individual handlers will filter based on their own level settings
logger.setLevel(logging.DEBUG)

# ============================================================================
# Usage Examples:
# ============================================================================
# from log import logger
#
# logger.debug("Detailed information for debugging")
# logger.info("General information about program flow")
# logger.warning("Warning message - something unexpected but not critical")
# logger.error("Error occurred but program continues")
# logger.critical("Critical error - program may crash")
