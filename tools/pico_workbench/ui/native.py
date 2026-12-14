"""Launch the Robot14 workbench. Accept the original --robot14 shortcut."""
import argparse

from robot14_tuning import Robot14Panel

if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--robot14', action='store_true')
    parser.parse_args()
    panel = Robot14Panel()
    panel.window.mainloop()
