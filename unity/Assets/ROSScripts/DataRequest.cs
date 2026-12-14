using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Std;
using System;

/// <summary>
/// Example script to publish multiple float values to different ROS2 topics.
/// </summary>
public class DataRequest : MonoBehaviour
{
    ROSConnection ros;
    public string treeWidthTopic = "tree_width";
    public string treeHeightTopic = "tree_height";
    public string variTopic = "vari";
    public string treeIdTopic = "tree_id";

    // The float values to publish
    public float treeWidth;
    public float treeHeight;
    public float vari;
    public int treeId;

    private System.Random random = new System.Random();

    void Start()
    {
        // Start the ROS connection
        ros = ROSConnection.GetOrCreateInstance();
        ros.RegisterPublisher<Float32Msg>(treeWidthTopic);
        ros.RegisterPublisher<Float32Msg>(treeHeightTopic);
        ros.RegisterPublisher<Float32Msg>(variTopic);
        ros.RegisterPublisher<Int32Msg>(treeIdTopic);
    }

    public void PublishTreeWidth()
    {
        treeWidth = (float)(random.NextDouble() * (2.0 - 0.5) + 0.5);
        Float32Msg treeWidthMsg = new Float32Msg(treeWidth);
        ros.Publish(treeWidthTopic, treeWidthMsg);

        // Set treeId to a random integer between 1 and 28
        treeId = random.Next(1, 29);
        Int32Msg treeIdMsg = new Int32Msg(treeId);
        ros.Publish(treeIdTopic, treeIdMsg);
    }

    public void PublishTreeHeight()
    {
        treeHeight = (float)(random.NextDouble() * (12.0 - 9.0) + 9.0);
        Float32Msg treeHeightMsg = new Float32Msg(treeHeight);
        ros.Publish(treeHeightTopic, treeHeightMsg);

        // Set treeId to a random integer between 1 and 28
        treeId = random.Next(1, 29);
        Int32Msg treeIdMsg = new Int32Msg(treeId);
        ros.Publish(treeIdTopic, treeIdMsg);
    }

    public void PublishVari()
    {
        vari = (float)(random.NextDouble() * (0.95 - 0.6) + 0.6);
        Float32Msg variMsg = new Float32Msg(vari);
        ros.Publish(variTopic, variMsg);

        // Set treeId to a random integer between 1 and 28
        treeId = random.Next(1, 29);
        Int32Msg treeIdMsg = new Int32Msg(treeId);
        ros.Publish(treeIdTopic, treeIdMsg);
    }
}
