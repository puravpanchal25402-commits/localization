import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/prajeeth/team_Swachhbot_ws/src/swachhbot_localization/install/localisation'
