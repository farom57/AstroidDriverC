# SGP4 (Vallado)

`SGP4.cpp` / `SGP4.h` : implémentation de référence de SGP4/SDP4 publiée par David Vallado avec
*Revisiting Spacetrack Report #3* (AIAA 2006-6753) et *Fundamentals of Astrodynamics and
Applications*, version du 12 mars 2020.

Copie sans modification (fins de ligne CRLF d'origine) du dossier `extension/` de
https://github.com/brandon-rhodes/python-sgp4, commit `8126f773923c2902719d45aab8bdb5cce86cf39d`.

Licence : ce code est diffusé librement par CelesTrak (https://celestrak.org/software/vallado-sw.php)
et repris tel quel par de nombreux projets ; le paquet python-sgp4 qui l'embarque est sous licence MIT.

Les fichiers de vérification de Vallado (`SGP4-VER.TLE`, `tcppver.out`) sont dans
`../../tools/sat_data/` et utilisés par `tools/sat_check`.
