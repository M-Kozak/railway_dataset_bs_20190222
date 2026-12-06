# Railway GPS Resilience: GPS Outages and Spoofing on the RailDriVE Dataset

CPS/COMP 6970 Capstone Project (Fall 2026), Michael Kozak, Auburn University

This project measures how long a rail vehicle can keep an accurate position when GPS is lost or spoofed, and how quickly a simple detector catches a slow GPS spoofing attack. It uses the open **RailDriVE** dataset (a 27-minute run of a research rail vehicle in Braunschweig, Germany) and the GPS/IMU Extended Kalman Filter (EKF) published with it. All results are scored against the dataset's iNat M200 reference position (ground truth).

This repository is a fork of the dataset authors' scripts ([tud-rmr/railway_dataset_bs_20190222](https://github.com/tud-rmr/railway_dataset_bs_20190222)). **My work is the 10 MATLAB files in `02_ekfFusion/`** listed below. Everything else is the original authors' code.

---

## Experiments

| Script | Question | Report section |
|---|---|---|
| `dataInventory.m` | What is in the data, and which columns are usable? | 3, 8 |
| `gpsVsImu.m` | Baseline + Exp. 1: how well do GPS and the IMU agree, and how fast does the IMU drift without GPS? | 7.1, 7.2 |
| `fallbackExperiment.m` | Exp. 2 + 3: after GPS is lost, how long do IMU only, odometer + gyro, and odometer + gyro + track map stay accurate? | 7.3, 7.4 |
| `spoofExperiment.m` | Exp. 4: how fast is a slow GPS drag-off attack detected, and how much does switching to the fallback help? | 7.5 |

---

## Directory Structure

```
<dataset root>/                    RailDriVE dataset (download separately, see below)
├── 2019-02-22_Session01/          recorded data: 01_raw, 02_processed, 03_reference
├── _description/  _maps/  _parameters/
└── _scripts/                      ← THIS REPOSITORY
    ├── _fcns/                     submodule: path setup, file loaders, ll2utm (authors)
    ├── _helperScripts/            data loaders (authors)
    ├── 01_processRawData/         raw → processed data (authors; not needed)
    ├── 02_ekfFusion/
    │   ├── _Ekf_Fcns/             submodule: runEkfFusion, stateTransitionFcn, ... (authors)
    │   ├── calcEkfFusionData.m    authors' EKF run
    │   ├── plotEkfFusionData.m    authors' EKF plots
    │   │
    │   │   --- my files ---
    │   ├── dataInventory.m        experiment: data inventory
    │   ├── gpsVsImu.m             experiment: baseline + Exp. 1
    │   ├── fallbackExperiment.m   experiment: Exp. 2 + 3
    │   ├── spoofExperiment.m      experiment: Exp. 4
    │   ├── rdLoad.m               helper: loads data, runs clean EKF, builds data struct D
    │   ├── fallbackRun.m          helper: simulates one GPS outage with one fallback method
    │   ├── imuPropagate.m         helper: IMU-only prediction with the EKF's motion model
    │   ├── spoofOffsetLatLon.m    helper: creates the drag-off spoofing offset
    │   ├── windowedNisDetector.m  helper: windowed chi-square spoofing detector
    │   └── exportToExcel.m        utility (optional): exports each sensor to an Excel sheet
    ├── .gitignore  .gitmodules
    └── README.md
```

Every file has a header explaining its purpose, inputs and outputs, and is split into numbered sections with comments.


## Requirements
|---|---|
| MATLAB 
| RailDriVE dataset | *RailDriVE February 2019 – Data Set for Rail Vehicle Positioning Experiments*, [doi:10.48328/tudatalib-166.3](https://doi.org/10.48328/tudatalib-166.3) (CC BY 4.0). |
| Included dependencies | `_fcns` ([railway_dataset_fcns](https://github.com/tud-rmr/railway_dataset_fcns)), including `ll2utm.m` (F. Beauducel, BSD license); `_Ekf_Fcns` ([railway_ekf_fusion_fcns](https://github.com/tud-rmr/railway_ekf_fusion_fcns)). Both are used unmodified. |

## Installation

1. **Download the dataset** from [doi:10.48328/tudatalib-166.3](https://doi.org/10.48328/tudatalib-166.3) and extract it. The folder must contain `2019-02-22_Session01`, `_description`, `_maps` and `_parameters`.

2. **Clone this repository into a folder named `_scripts` inside the dataset folder**, with its submodules:
   ```bash
   cd <dataset root>
   git clone --recursive <this repository URL> _scripts
   ```

3. **Check the submodules are not empty.** `_scripts/_fcns/setDatasetPaths.m` and `_scripts/02_ekfFusion/_Ekf_Fcns/runEkfFusion.m` must exist. If they don't (the submodule links use SSH), run from `_scripts`:
   ```bash
   git config submodule._fcns.url https://github.com/tud-rmr/railway_dataset_fcns.git
   git config submodule.02_ekfFusion/_Ekf_Fcns.url https://github.com/tud-rmr/railway_ekf_fusion_fcns.git
   git submodule update --init
   ```

No other configuration is needed. Settings such as thresholds, attack speeds and window length are at the top of each experiment script under `%% 1) SETTINGS`.

---

## Running

In MATLAB:

```matlab
cd '<dataset root>/_scripts/02_ekfFusion'
which setDatasetPaths     % should print a path; if "not found", see Installation step 3

clear; dataInventory        % optional: data inventory
clear; gpsVsImu             % baseline + Experiment 1
clear; fallbackExperiment   % Experiments 2 + 3
clear; spoofExperiment      % Experiment 4 (slowest: runs the full EKF 7 times)
clear; exportToExcel        % optional: sensor data to Excel
```

Always `clear` before each script. They share variable names. The first run is slower because the dataset loaders cache the data as `.mat` files.

---

## Inputs and Expected Outputs

**Input:** the processed and reference data of session 1 of the RailDriVE dataset (Javad GPS 5 Hz, Xsens IMU 100 Hz, odometer, track map, iNat M200 reference). No other input is needed.

Outputs are written to the current folder (`02_ekfFusion`) and are not stored in the repository (see `.gitignore`):

| Script | Files | Figures | Printed in the Command Window |
|---|---|---|---|
| `dataInventory.m` | `data_inventory_sensors.csv`, `data_inventory_fields.csv` | – | sensor table, usable columns |
| `gpsVsImu.m` | `gps_vs_imu.csv` (+ `.xlsx`) | positions; GPS–IMU gap and errors vs. time | median errors, median gap, IMU-only drift |
| `fallbackExperiment.m` | `fallback_experiment.xlsx` (sheets `Summary`, `PerOutage`) | median error vs. time without GPS | summary table |
| `spoofExperiment.m` | `spoof_experiment.xlsx` (sheet `Results`) | detection delay; one scenario in detail | threshold scale, results table |
| `exportToExcel.m` | `RailDriVE_data.xlsx` (one sheet per sensor) | – | sheet info |

**Sample results** (values as in the report, rounded):

| Measure | Result |
|---|---|
| EKF (GPS + IMU) median error | ~1.2 m |
| Median gap, GPS vs. 1-second IMU prediction | ~0.34 m |
| IMU only: median time to pass 100 m (53 outages) | ~68 s |
| Odometer + gyro + track map: median error after 5 min | ~13 m |
| Spoofing: attacks detected | 6 of 6 (5 only once the train stopped or reversed) |
| Clean-run false alarms after calibration | 0 |

---



## Credits and License

- Dataset: H. Winter and M. Roth, *RailDriVE February 2019*, TUdatalib, [doi:10.48328/tudatalib-166.3](https://doi.org/10.48328/tudatalib-166.3) (CC BY 4.0). Described in M. Roth and H. Winter, "An Open Data Set for Rail Vehicle Positioning Experiments," IEEE ITSC 2020.
- Dataset scripts, loaders and EKF: [tud-rmr](https://github.com/tud-rmr) (original repository and submodules).
- `ll2utm.m`: F. Beauducel (BSD license), included in `_fcns/3rdPartyFcns`.
- Full report: *GPS-Denied Position, Navigation, and Timing Resilience for Railway Systems*, CPS/COMP 6970 Final Report, Fall 2026.
