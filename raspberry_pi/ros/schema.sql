CREATE TABLE plants (
    id INTEGER PRIMARY KEY,
    scientific_name TEXT NOT NULL COLLATE NOCASE UNIQUE
        CHECK (trim(scientific_name) = scientific_name AND scientific_name <> ''),
    local_name_ar TEXT NOT NULL CHECK (length(trim(local_name_ar)) > 0)
) STRICT;
CREATE TABLE watering_profiles (
    id INTEGER PRIMARY KEY,
    plant_id INTEGER NOT NULL REFERENCES plants(id),
    soil_type TEXT NOT NULL CHECK (length(trim(soil_type)) > 0),
    pot_volume_min_l REAL CHECK (pot_volume_min_l > 0),
    pot_volume_max_l REAL CHECK (pot_volume_max_l > 0),
    start_below_pct REAL NOT NULL CHECK (start_below_pct BETWEEN 0 AND 100),
    target_min_pct REAL NOT NULL CHECK (target_min_pct BETWEEN 0 AND 100),
    target_max_pct REAL NOT NULL CHECK (target_max_pct BETWEEN 0 AND 100),
    dose_ml REAL NOT NULL CHECK (dose_ml > 0),
    max_cycle_ml REAL NOT NULL CHECK (max_cycle_ml >= dose_ml),
    recheck_delay_s INTEGER NOT NULL CHECK (recheck_delay_s > 0),
    approved_by TEXT NOT NULL CHECK (length(trim(approved_by)) > 0),
    notes TEXT,
    CHECK (pot_volume_min_l IS NULL OR pot_volume_max_l IS NULL
        OR pot_volume_min_l <= pot_volume_max_l),
    CHECK (start_below_pct <= target_min_pct AND target_min_pct < target_max_pct),
    UNIQUE (plant_id, id)
) STRICT;
CREATE TABLE sensor_readings (
    id INTEGER PRIMARY KEY,
    plant_id INTEGER REFERENCES plants(id),
    aruco_id INTEGER CHECK (aruco_id >= 0),
    measured_at_utc TEXT NOT NULL DEFAULT CURRENT_TIMESTAMP,
    raw_adc INTEGER CHECK (raw_adc >= 0),
    moisture_pct REAL CHECK (moisture_pct BETWEEN 0 AND 100),
    CHECK (raw_adc IS NOT NULL OR moisture_pct IS NOT NULL)
) STRICT;
CREATE TABLE watering_logs (
    id INTEGER PRIMARY KEY,
    plant_id INTEGER REFERENCES plants(id),
    profile_id INTEGER,
    aruco_id INTEGER CHECK (aruco_id >= 0),
    logged_at_utc TEXT NOT NULL DEFAULT CURRENT_TIMESTAMP,
    moisture_before_pct REAL CHECK (moisture_before_pct BETWEEN 0 AND 100),
    moisture_after_pct REAL CHECK (moisture_after_pct BETWEEN 0 AND 100),
    water_delivered_ml REAL CHECK (water_delivered_ml >= 0),
    outcome TEXT NOT NULL CHECK (outcome IN ('completed', 'skipped', 'stopped', 'failed')),
    reason TEXT,
    CHECK (profile_id IS NULL OR plant_id IS NOT NULL),
    FOREIGN KEY (plant_id, profile_id) REFERENCES watering_profiles(plant_id, id)
) STRICT;
CREATE TABLE pot_identity(
      aruco_id INTEGER PRIMARY KEY CHECK(aruco_id BETWEEN 0 AND 49),
      plant_id INTEGER NOT NULL REFERENCES plants(id),
      score REAL NOT NULL CHECK(score BETWEEN 0 AND 1),
      identified_utc TEXT NOT NULL DEFAULT CURRENT_TIMESTAMP
    ) STRICT;
CREATE TABLE pending_identity(
      aruco_id INTEGER PRIMARY KEY CHECK(aruco_id BETWEEN 0 AND 49),
      photo BLOB NOT NULL, reason TEXT NOT NULL,
      captured_utc TEXT NOT NULL DEFAULT CURRENT_TIMESTAMP
    ) STRICT;
CREATE INDEX sensor_readings_plant_time ON sensor_readings(plant_id, measured_at_utc);
CREATE INDEX watering_logs_plant_time ON watering_logs(plant_id, logged_at_utc);
CREATE VIEW plant_watering_profiles AS
SELECT
    plants.scientific_name,
    plants.local_name_ar,
    watering_profiles.*
FROM plants
JOIN watering_profiles ON watering_profiles.plant_id = plants.id;
CREATE INDEX by_pot_reading ON sensor_readings(aruco_id,plant_id,id);
CREATE INDEX by_pot_watering ON watering_logs(aruco_id,plant_id,id);
