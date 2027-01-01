# ViraBot on Raspberry Pi

See Guide-AR.md. From this directory run python3 install.py --check before installation. On a fresh checkout it initializes an empty virabot.db from schema.sql. To use a private database instead, supply it before the first check. Existing installed databases are preserved. No private data or API keys are distributed.

ViraBot.html is the standalone web build from Website/Demo. The optional Windows camera preview identify_plant.py reads VIRABOT_CAMERA_URL. The Pi camera worker uses Picamera2. Use the ros subdirectory for optional manual control with the MegaPi sketch. Autonomous missions remain simulation only.
