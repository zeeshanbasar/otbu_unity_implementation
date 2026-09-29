using UnityEngine;
using System.Collections;
using System.IO;
using System.Net;
using System.Net.Sockets;
using System.Text;
using System.Threading;

public class TerrainDataController : MonoBehaviour
{
    public Terrain terrain;
    public Camera orthoCam;
    public int resolution = 100;
    
    // Server settings - Unity listens for Python commands
    public int unityListenPort = 8888;
    private TcpListener commandListener;
    private Thread listenerThread;
    private bool isRunning = false;
    
    // File path for data exchange
    private string dataFilePath;
    
    void Start()
    {
        if (terrain == null)
            terrain = Terrain.activeTerrain;
            
        if (orthoCam == null)
            orthoCam = Camera.main;
        
        dataFilePath = Path.Combine(Application.dataPath, "terrain_data.json");
        
        // Start listening for Python commands
        StartCommandListener();
    }
    
    void StartCommandListener()
    {
        isRunning = true;
        listenerThread = new Thread(new ThreadStart(ListenForCommands));
        listenerThread.IsBackground = true;
        listenerThread.Start();
        Debug.Log($"Unity listening for commands on port {unityListenPort}");
    }
    
    void ListenForCommands()
    {
        try
        {
            commandListener = new TcpListener(IPAddress.Any, unityListenPort);
            commandListener.Start();
            
            while (isRunning)
            {
                if (commandListener.Pending())
                {
                    TcpClient client = commandListener.AcceptTcpClient();
                    NetworkStream stream = client.GetStream();
                    
                    byte[] buffer = new byte[1024];
                    int bytesRead = stream.Read(buffer, 0, buffer.Length);
                    string message = Encoding.UTF8.GetString(buffer, 0, bytesRead);
                    
                    // Process command on main thread
                    UnityMainThreadDispatcher.Instance().Enqueue(() => ProcessCommand(message));
                    
                    // Send acknowledgment
                    byte[] response = Encoding.UTF8.GetBytes("OK");
                    stream.Write(response, 0, response.Length);
                    
                    client.Close();
                }
                Thread.Sleep(10);
            }
        }
        catch (System.Exception e)
        {
            Debug.LogError("Listener error: " + e.Message);
        }
    }
    
    void ProcessCommand(string commandJson)
    {
        try
        {
            CameraCommand command = JsonUtility.FromJson<CameraCommand>(commandJson);
            
            if (command.action == "move")
            {
                MoveCameraAndCapture(command.x, command.y, command.z);
            }
            else if (command.action == "capture")
            {
                CaptureTerrainData();
            }
        }
        catch (System.Exception e)
        {
            Debug.LogError("Error processing command: " + e.Message);
        }
    }
    
    void MoveCameraAndCapture(float x, float y, float z)
    {
        // Move camera to new position
        orthoCam.transform.position = new Vector3(x, y, z);
        Debug.Log($"Camera moved to ({x}, {y}, {z})");
        
        // Wait a frame for physics/rendering to settle
        StartCoroutine(CaptureAfterDelay(0.1f));
    }
    
    IEnumerator CaptureAfterDelay(float delay)
    {
        yield return new WaitForSeconds(delay);
        CaptureTerrainData();
    }
    
    void CaptureTerrainData()
    {
        TerrainData data = SampleTerrain();
        string json = JsonUtility.ToJson(data, true);
        
        // Write to file
        File.WriteAllText(dataFilePath, json);
        Debug.Log($"Terrain data captured and saved to {dataFilePath}");
    }
    
    TerrainData SampleTerrain()
    {
        TerrainData data = new TerrainData();
        data.x = new float[resolution];
        data.y = new float[resolution];
        data.z = new float[resolution][];
        
        // Get camera bounds in world space
        float camHeight = orthoCam.orthographicSize * 2f;
        float camWidth = camHeight * orthoCam.aspect;
        
        Vector3 camPos = orthoCam.transform.position;
        float minX = camPos.x - camWidth / 2f;
        float maxX = camPos.x + camWidth / 2f;
        float minZ = camPos.z - camHeight / 2f;
        float maxZ = camPos.z + camHeight / 2f;
        
        // Generate x coordinate array (columns, left to right)
        for (int i = 0; i < resolution; i++)
        {
            data.x[i] = Mathf.Lerp(minX, maxX, i / (float)(resolution - 1));
        }
        
        // Generate y coordinate array (rows, bottom to top)
        for (int i = 0; i < resolution; i++)
        {
            data.y[i] = Mathf.Lerp(minZ, maxZ, i / (float)(resolution - 1));
        }
        
        // Sample height data: z[row][column]
        // Row 0 corresponds to y[0] (bottom), Column 0 corresponds to x[0] (left)
        for (int row = 0; row < resolution; row++)
        {
            data.z[row] = new float[resolution];
            for (int col = 0; col < resolution; col++)
            {
                float worldX = data.x[col];
                float worldZ = data.y[row];
                
                // Raycast downward from above terrain
                RaycastHit hit;
                Vector3 rayStart = new Vector3(worldX, camPos.y + 100f, worldZ);
                
                if (Physics.Raycast(rayStart, Vector3.down, out hit, Mathf.Infinity))
                {
                    data.z[row][col] = hit.point.y;
                }
                else
                {
                    // Fallback: sample terrain height directly
                    data.z[row][col] = terrain.SampleHeight(new Vector3(worldX, 0, worldZ));
                }
            }
        }
        
        return data;
    }
    
    void OnApplicationQuit()
    {
        isRunning = false;
        if (commandListener != null)
            commandListener.Stop();
        if (listenerThread != null)
            listenerThread.Abort();
    }
}

[System.Serializable]
public class TerrainData
{
    public float[] x;
    public float[] y;
    public float[][] z;
}

[System.Serializable]
public class CameraCommand
{
    public string action; // "move" or "capture"
    public float x;
    public float y;
    public float z;
}