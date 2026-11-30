"""Dimensiones, mapa de obstáculos y destinos. Las poses de entrada son solo verdad de evaluación."""
COLORS = ('blue','red','green')
ZONES = {'blue':(-2.35,-2.15), 'red':(-2.35,2.15), 'green':(-2.35,0.)}
TRUTH = {'blue':(2.65,1.95), 'red':(2.75,-2.05), 'green':(3.12,.10)}
OBSTACLES = ((.15,0.,.55,1.20),(-.65,1.15,.40,.40))
HALF_X, HALF_Y = 5.,4.
START = (-3.45,-.85)
DOCK_OFFSET=.454
FORK_ROOT=.185
FORK_TIP=.545
PALLET_TOP=.094
CARGO_TOP=PALLET_TOP+.45
LIFT_TARGET=.20
ARRIVAL=1.50
PALLET_SIZE=.50
EMPTY_RADIUS=.99
LOADED_RADIUS=1.12
