import sys
sys.path.append("/home/shahriar/Freenove_4WD_Smart_Car_Kit_for_Raspberry_Pi/Code/Server")
from motor import Ordinary_Car
car = Ordinary_Car()
car.set_motor_model(0, 0, 0, 0)
print("Motors stopped")
