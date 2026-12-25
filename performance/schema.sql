PRAGMA foreign_keys = ON;
CREATE TABLE generation (id INTEGER PRIMARY KEY, avion TEXT NOT NULL, source TEXT NOT NULL, empreinte TEXT NOT NULL UNIQUE,   -- code + paramètres + grille
                         cree_le TEXT NOT NULL, avertissement TEXT NOT NULL);
CREATE TABLE parametre (generation INTEGER NOT NULL REFERENCES generation, nom TEXT, valeur REAL NOT NULL, unite TEXT NOT NULL,
                        origine TEXT NOT NULL CHECK (origine IN ('fiche', 'cale', 'hypothese')), PRIMARY KEY (generation, nom));
-- Dans les trois tables : un point que l'avion ne peut pas tenir garde sa ligne, avec la raison ; il n'est jamais supprimé en silence.
CREATE TABLE decollage (generation INTEGER NOT NULL REFERENCES generation, masse REAL, ecart_isa REAL, terrain_ft REAL, vent_kt REAL,
                        longueur_m REAL, v2_kt REAL, limite TEXT, raison TEXT, PRIMARY KEY (generation, masse, ecart_isa, terrain_ft, vent_kt),
                        CHECK ((longueur_m IS NULL) = (raison IS NOT NULL)));
CREATE TABLE montee (generation INTEGER NOT NULL REFERENCES generation, masse REAL, ecart_isa REAL, niveau REAL,
                     vz_ft_min REAL, temps_min REAL, distance_nm REAL, carburant_kg REAL, raison TEXT, PRIMARY KEY (generation, masse, ecart_isa, niveau),
                     CHECK ((temps_min IS NULL) = (raison IS NOT NULL)));
CREATE TABLE croisiere (generation INTEGER NOT NULL REFERENCES generation, regime TEXT CHECK (regime IN ('max', 'economique')), masse REAL, ecart_isa REAL, niveau REAL,
                        tas_kt REAL, cas_kt REAL, debit_kg_h REAL, nm_par_kg REAL, limite TEXT, raison TEXT, PRIMARY KEY (generation, regime, masse, ecart_isa, niveau),
                        CHECK ((tas_kt IS NULL) = (raison IS NOT NULL)));
CREATE TABLE controle (generation INTEGER NOT NULL REFERENCES generation, nom TEXT, reussi INTEGER NOT NULL, detail TEXT NOT NULL, PRIMARY KEY (generation, nom));
CREATE TABLE comparaison (generation INTEGER NOT NULL REFERENCES generation, groupe TEXT, nom TEXT, publie REAL, unite TEXT, modele REAL, ecart REAL,
                          PRIMARY KEY (generation, groupe, nom));
