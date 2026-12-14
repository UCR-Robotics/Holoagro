using System.Collections;
using System.Collections.Generic;
using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Sensor;
using System;

public class DataSubscriber : MonoBehaviour
{
    public GameObject button; // Assign your button object in the inspector
    public Renderer imageRenderer; // Assign the Renderer component of the GameObject where you want to display the image

    private ROSConnection ros;
    private Texture2D texture2D;
    private byte[] imageData;
    private bool isMessageReceived = false;
    private bool isSubscribed = false;

    void Start()
    {
        // Initialize ROS connection
        ros = ROSConnection.GetOrCreateInstance();
        texture2D = new Texture2D(640, 480, TextureFormat.RGB24, false);
    }

    public void OnButtonPress()
    {
        if (!isSubscribed)
        {
            ros.Subscribe<CompressedImageMsg>("/image_topic/compressed", ShowImage);
            isSubscribed = true;
        }
    }

    private void Update()
    {
        if (isMessageReceived)
        {
            ProcessImage();
        }
    }

    void ShowImage(CompressedImageMsg imageMessage)
    {
        imageData = imageMessage.data;
        isMessageReceived = true;
    }

    void ProcessImage()
    {
        texture2D.LoadImage(imageData);
        texture2D.Apply();
        imageRenderer.material.mainTexture = texture2D;
        isMessageReceived = false;
    }
}

//using System.Collections;
//using System.Collections.Generic;
//using UnityEngine;
//using CompressedImage = RosMessageTypes.Sensor.CompressedImageMsg;
//using Image = RosMessageTypes.Sensor.ImageMsg;
//using Unity.Robotics.ROSTCPConnector;
//using RosMessageTypes.Sensor;
//using System;

//public class DataSubscriber : MonoBehaviour
//{
//    ROSConnection ros;
//    //public GameObject dome;
//    private Texture2D texture2D;
//    private byte[] imageData;
//    private bool isMessageReceived;
//    // Start is called before the first frame update
//    public bool activated = false;
//    void Start()
//    {
//        ros = ROSConnection.GetOrCreateInstance();
//        // FOR SPOT ros.Subscribe<CompressedImage>("/arcs/camera/hand/compressed", ShowImage);
//        // FOR Unitree Go2
//        // ros.Subscribe<CompressedImage>("/camera/camera/color/image_raw", ShowImage);
//        // ros.Subscribe<CompressedImage>("/image_topic/compressed", ShowImage);
//        //for Tello Drone
//        ros.Subscribe<Image>("/camera/image_raw", ShowImage);
//        // FOR SPOT ros.Subscribe<JointStateMsg>("/joint_states", ChangeImagePlaneAngle);
//        //FOR UNITREE Go2
//        texture2D = new Texture2D(640, 480);
//        gameObject.GetComponent<Renderer>().material = new Material(Shader.Find("Standard"));
//    }

//    private void Update()
//    {
//        if (isMessageReceived)
//            ProcessImage();


//    }

//    void ShowImage(Image ImgMsg)
//    {
//        imageData = ImgMsg.data;
//        isMessageReceived = true;
//        //Debug.Log(ImgMsg.format);
//    }

//    void ProcessImage()
//    {
//        texture2D.LoadImage(imageData);
//        texture2D.Apply();
//        gameObject.GetComponent<Renderer>().material.mainTexture = texture2D;
//        isMessageReceived = false;
//    }
//}


//using System.Collections;
//using System.Collections.Generic;
//using UnityEngine;
//using Image = RosMessageTypes.Sensor.ImageMsg;
//using Unity.Robotics.ROSTCPConnector;
//using RosMessageTypes.Sensor;
//using System;

//public class DataSubscriber : MonoBehaviour
//{
//    ROSConnection ros;
//    private Texture2D texture2D;
//    private byte[] imageData;
//    private bool isMessageReceived;
//    public bool activated = false;

//    void Start()
//    {
//        ros = ROSConnection.GetOrCreateInstance();
//        ros.Subscribe<Image>("/camera/image_raw", ShowImage);
//        texture2D = new Texture2D(640, 480, TextureFormat.RGBA32, false);
//        gameObject.GetComponent<Renderer>().material = new Material(Shader.Find("Unlit/Texture"));
//    }

//    private void Update()
//    {
//        if (isMessageReceived)
//        {
//            ProcessImage();
//            isMessageReceived = false;  // Reset flag
//        }
//    }

//    void ShowImage(Image ImgMsg)
//    {
//        imageData = ImgMsg.data;
//        isMessageReceived = true;
//        Debug.Log("Image received with data length: " + imageData.Length);
//    }

//    void ProcessImage()
//    {
//        if (texture2D.LoadImage(imageData))
//        {
//            texture2D.Apply();
//            gameObject.GetComponent<Renderer>().material.mainTexture = texture2D;
//            Debug.Log("Texture applied to material.");
//        }
//        else
//        {
//            Debug.LogError("Failed to load image data.");
//        }
//    }
//}
