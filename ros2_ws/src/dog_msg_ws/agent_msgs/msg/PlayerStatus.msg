builtin_interfaces/Time    stamp

uint8   state   # 0: stopped; 1: playing; 2: paused; 3: other playing status
uint8   mode    # 0: sequence; 1: cycle, 2: random
float64 speed

string  kwargs  # other key-value info in json string
