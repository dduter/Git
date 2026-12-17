CREATE TABLE inspections (
    id      INTEGER PRIMARY KEY AUTOINCREMENT,
    time    TEXT DEFAULT (datetime('now', 'localtime')),
    serial  TEXT,
    level   TEXT,
    result  TEXT NOT NULL CHECK (result IN ('PASS', 'MISMATCH', 'UNREGISTERED', 'CODE_CONFLICT', 'RETAKE')),
    reason  TEXT
, defect TEXT CHECK (defect IN ('none', 'damaged', 'contaminated')), route TEXT CHECK (route IN ('straight', 'divert', 'decon')));
CREATE TABLE sqlite_sequence(name,seq);
CREATE TABLE pallets (
    pallet    TEXT PRIMARY KEY,
    level     TEXT NOT NULL CHECK (level IN ('intermediate', 'low')),
    location  TEXT,
    time      TEXT
);
CREATE TABLE drums (
    serial    TEXT PRIMARY KEY,
    level     TEXT NOT NULL CHECK (level IN ('intermediate', 'low')),
    date      TEXT,
    radrate   REAL,
    pallet    TEXT    REFERENCES pallets(pallet),
    overpack  INTEGER REFERENCES overpacks(overpack),
    CHECK (pallet IS NULL OR overpack IS NULL)
);
CREATE TRIGGER check_pallet_update
BEFORE UPDATE OF pallet ON drums
WHEN NEW.pallet IS NOT NULL
BEGIN
    SELECT RAISE(ABORT, '드럼과 팔레트의 준위가 다름')
    WHERE NEW.level <> (SELECT level FROM pallets WHERE pallet = NEW.pallet);

    SELECT RAISE(ABORT, '팔레트가 가득 참 (최대 4개)')
    WHERE (SELECT COUNT(*) FROM drums WHERE pallet = NEW.pallet AND serial <> NEW.serial) >= 4;
END;
CREATE TRIGGER check_pallet_insert
BEFORE INSERT ON drums
WHEN NEW.pallet IS NOT NULL
BEGIN
    SELECT RAISE(ABORT, '드럼과 팔레트의 준위가 다름')
    WHERE NEW.level <> (SELECT level FROM pallets WHERE pallet = NEW.pallet);

    SELECT RAISE(ABORT, '팔레트가 가득 참 (최대 4개)')
    WHERE (SELECT COUNT(*) FROM drums WHERE pallet = NEW.pallet) >= 4;
END;
CREATE TABLE IF NOT EXISTS "overpacks" (
    overpack  INTEGER PRIMARY KEY AUTOINCREMENT,
    reason    TEXT NOT NULL CHECK (reason IN ('damaged', 'high_dose', 'contaminated', 'decon_fail')),
    time      TEXT DEFAULT (datetime('now', 'localtime')),
    location  TEXT
);
CREATE VIEW drum_location AS
SELECT d.serial, d.level, d.radrate,
       CASE WHEN d.pallet   IS NOT NULL THEN '팔레트 ' || d.pallet
            WHEN d.overpack IS NOT NULL THEN '오버팩 ' || d.overpack
            ELSE '미처리' END AS 담긴곳,
       COALESCE(p.location, o.location) AS 위치
FROM drums d
LEFT JOIN pallets   p ON d.pallet   = p.pallet
LEFT JOIN overpacks o ON d.overpack = o.overpack
/* drum_location(serial,level,radrate,"담긴곳","위치") */;
