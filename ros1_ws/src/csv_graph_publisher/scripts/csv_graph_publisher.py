#!/usr/bin/env python

import rospy
from std_msgs.msg import Float32, Int32
from sensor_msgs.msg import CompressedImage, Image
import matplotlib.pyplot as plt
import pandas as pd
import cv2
from cv_bridge import CvBridge
import numpy as np
import os

class CSVGraphPublisher:
    def __init__(self):
        self.publisher_compressed = rospy.Publisher('/image_topic/compressed', CompressedImage, queue_size=10)
        self.publisher_raw = rospy.Publisher('/image_topic/raw', Image, queue_size=10)
        self.bridge = CvBridge()
        self.timer = rospy.Timer(rospy.Duration(5.0), self.publish_graph)
        rospy.loginfo('CSV Graph Publisher Node has been started.')

        # Initialize data storage
        self.data = {
            'Tree ID': [],
            'Width': [],
            'Height': [],
            'Average NDVI': []
        }

        # Create subscribers
        rospy.Subscriber('tree_id', Int32, self.tree_id_callback)
        rospy.Subscriber('tree_width', Float32, self.tree_width_callback)
        rospy.Subscriber('tree_height', Float32, self.tree_height_callback)
        rospy.Subscriber('avg_ndvi', Float32, self.avg_ndvi_callback)

    def tree_id_callback(self, msg):
        self.data['Tree ID'].append(msg.data)

    def tree_width_callback(self, msg):
        self.data['Width'].append(msg.data)

    def tree_height_callback(self, msg):
        self.data['Height'].append(msg.data)

    def avg_ndvi_callback(self, msg):
        self.data['Average NDVI'].append(msg.data)

    def publish_graph(self, event):
        # Ensure all lists in self.data are of the same length
        max_length = max(len(self.data[key]) for key in self.data)
        for key in self.data:
            while len(self.data[key]) < max_length:
                self.data[key].append(None)  # or use np.nan for numerical data

        # Read the existing CSV file
        csv_path = os.path.expanduser(os.environ.get('HOLOAGRO_TREE_CSV', 'tree_data.csv'))
        df = pd.read_csv(csv_path) if os.path.exists(csv_path) else pd.DataFrame(columns=self.data.keys())

        # Update the DataFrame with new data
        new_data = pd.DataFrame(self.data)
        df = pd.concat([df, new_data], ignore_index=True)

        # Save the updated DataFrame back to the CSV file
        df.to_csv(csv_path, index=False)

        # Generate the graph
        fig, ax = plt.subplots()

        # Convert the Pandas Series to NumPy arrays
        tree_id_array = np.array(df['Tree ID'])
        width_array = np.array(df['Width'])
        height_array = np.array(df['Height'])
        avg_ndvi_array = np.array(df['Average NDVI'])

        ax.plot(tree_id_array, width_array, label='Width')
        ax.plot(tree_id_array, height_array, label='Height')
        ax.plot(tree_id_array, avg_ndvi_array, label='Average NDVI')
        ax.set_xlabel('Tree ID')
        ax.set_ylabel('Values')
        ax.legend()

        # Save the plot to a PNG file
        graph_path = os.path.expanduser(os.environ.get('HOLOAGRO_GRAPH_PNG', 'graph.png'))
        plt.savefig(graph_path)
        plt.close(fig)

        # Read the PNG file and convert it to a ROS image message
        image = cv2.imread(graph_path)
        compressed_image_msg = self.bridge.cv2_to_compressed_imgmsg(image)
        raw_image_msg = self.bridge.cv2_to_imgmsg(image, encoding='bgr8')

        # Publish the image messages
        self.publisher_compressed.publish(compressed_image_msg)
        self.publisher_raw.publish(raw_image_msg)
        rospy.loginfo('Published graph image.')

        # Clear the data storage for the next round of updates
        self.data = {
            'Tree ID': [],
            'Width': [],
            'Height': [],
            'Average NDVI': []
        }

def main():
    rospy.init_node('csv_graph_publisher', anonymous=True)
    node = CSVGraphPublisher()
    rospy.spin()

if __name__ == '__main__':
    main()


