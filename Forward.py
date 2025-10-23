from time import sleep
import socket
import numpy as np
import matlab.engine

def send_tcp_packet(server_ip, server_port, message):
    try:
        # Create a TCP socket
        client_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)

        # Connect to the server
        client_socket.connect((server_ip, server_port))
        print(f"Connected to {server_ip}:{server_port}")

        # Send the message
        client_socket.sendall(message.encode('utf-8'))
        print(f"Sent: {message}")

        # Optionally receive a response (if server sends one)
        response = client_socket.recv(1024).decode('utf-8')
        print(f"Received: {response}")

    except socket.error as e:
        print(f"Error: {e}")

    finally:
        # Close the connection
        client_socket.close()
        print("Connection closed.")

def get_angles(joints: str):
    home = [-124.622, -38.788, 102.501, -155.654, -94.482, 27.510]
    largelist = [home]

    for joint in joints.strip().split("\n"):
        if joint.strip() == "":
            continue
        smalllist = [float(angle) for angle in joint.strip().split()]
        largelist.append(smalllist)
    return largelist

class MatlabIKController:
    def __init__(self):
        self.eng = matlab.engine.start_matlab()
        
    def get_joint_angles(self, image_path):
        home = [-124.622, -38.788, 102.501, -155.654, -94.482, 27.510]
        try:
            matlab_result = self.eng.cobotLineFollower(image_path) # here it is self.eng.nameOfMatlabFile (without .m)
            arr = np.array(matlab_result._data).reshape(matlab_result.size[::-1]).T
            angles = [[round(val, 4) for val in row] for row in arr]
            angles.insert(0, home)
            return angles

        except Exception as e:
            print(f"MATLAB Error: {str(e)}")
            return None
            
    def __del__(self):
        self.eng.quit()

if __name__ == "__main__":
    image_path = "images/curve1.jpeg"
    ik = MatlabIKController()
    angles_set = ik.get_joint_angles(image_path)
    SERVER_IP = "192.168.1.159"
    SERVER_PORT = 5001
    for a_set in angles_set:
        MESSAGE = f"set_angles({a_set[0]}, {a_set[1]}, {a_set[2]}, {a_set[3]}, {a_set[4]}, {a_set[5]}, 500)"
        send_tcp_packet(SERVER_IP, SERVER_PORT, MESSAGE)
        send_tcp_packet(SERVER_IP, SERVER_PORT, "wait_command_done()")
