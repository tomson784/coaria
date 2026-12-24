"""COARIA terrain package (T0 heightfield, vessel loads).

Extension points (docs/extending/): `protocol.TerrainModel` lists what the backends use of the
terrain; `protocol.ledger_errors` checks the volume ledger; `protocol.register_material` adds a
material in-process. Nothing is imported here, so `import coaria.terrain` stays cheap.
"""
