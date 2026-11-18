# ViraBot – Plant Identification 🌱

Identify a plant using a live camera and the Pl@ntNet API. The program displays the scientific name of the highest-ranked result.

## Requirements

- Python 3
- A connected camera
- Internet connection
- A Pl@ntNet API key from https://my.plantnet.org/

## Install Dependencies

Open a terminal inside the `plant_identification` folder and run:

```powershell
py -m pip install requests opencv-python
```

## Configure the API Key on Windows

Complete these steps once per Windows user account on each computer.

Run the following command, paste your API key when prompted, and press Enter:

```powershell
$env:PLANTNET_API_KEY = Read-Host "Paste your API key"
```

Save the key for future sessions:

```powershell
[Environment]::SetEnvironmentVariable("PLANTNET_API_KEY", $env:PLANTNET_API_KEY, "User")
```

You can run the program immediately in the same terminal. Fully close and reopen VS Code so future terminals can read the saved key.

Keep your API key outside the repository.

## Run the Program

From the folder containing `identify_plant.py`, run:

```powershell
py identify_plant.py
```

The program:

- Opens the camera automatically.
- Starts the first identification after two seconds.
- Displays one scientific name for the highest-ranked result.
- Waits five seconds after each request finishes before scanning again.

Point the camera at one plant with clearly visible leaves or flowers.

To exit, select the camera window and press **Q**. An active request may take time to finish before the process exits.

## Select a Camera

The default camera setting is:

```python
CAMERA_INDEX = 0
```

To try another connected camera, change it to:

```python
CAMERA_INDEX = 1
```

Save the file and restart the program.

## Notes

- Each identification request uses part of your daily API quota, including repeated scans of the same plant.
- Identification speed depends on the internet connection and API response time.
- The displayed species is the service's highest-ranked prediction.
- Each new computer needs its own dependency installation and API key setup.
- These setup commands are for Windows PowerShell. Raspberry Pi requires Linux-specific setup.
```
