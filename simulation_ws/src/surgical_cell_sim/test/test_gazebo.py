from surgical_cell_sim.gazebo import gz_commands
from surgical_cell_sim.guard import controller_processes


def test_server_and_window_are_separate_processes():
    server, window = gz_commands('/x/gz', 'w.sdf', 'motor', gui=True)
    assert '-s' in server and '-g' not in server and 'w.sdf' in server
    assert '-g' in window and '-s' not in window
    assert len(gz_commands('/x/gz', 'w.sdf', 'motor', gui=False)) == 1
    lines = [' '.join(server), ' '.join(window)]
    assert controller_processes(lines) == lines      # la protección sigue detectándolos
