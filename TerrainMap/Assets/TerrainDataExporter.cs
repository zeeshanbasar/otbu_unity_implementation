using UnityEngine;
using System.IO;
using System.Text;
using System.Net;
using System.Net.Sockets;
using System.Threading;
using System.Collections.Generic;
using System.Collections.Concurrent;

public class TerrainDataExporter : MonoBehaviour
{
    public Camera orthographicCamera;
    public Terrain terrain;
    public int resolution = 100;
    public int port = 5555;
    
    [Header("Trajectory Visualization")]
    public bool showTrajectory = true;
    public Color trajectoryColor = Color.red;
    public float trajectoryWidth = 0.5f;
    public Material trajectoryMaterial;
    
    private TcpListener server;
    private Thread serverThread;
    private volatile bool isRunning = false;
    private readonly ConcurrentQueue<MainThreadRequest> pendingRequests =
        new ConcurrentQueue<MainThreadRequest>();
    
    // Trajectory tracking
    private LineRenderer trajectoryLine;
    private List<Vector3> trajectoryPoints = new List<Vector3>();
    
    void Start()
    {
        SetupTrajectoryLine();
        StartServer();
    }
    
    void SetupTrajectoryLine()
    {
        // Create a new GameObject for the line renderer
        GameObject lineObj = new GameObject("CameraTrajectory");
        lineObj.transform.SetParent(transform);
        
        trajectoryLine = lineObj.AddComponent<LineRenderer>();
        
        // Configure line renderer
        trajectoryLine.startWidth = trajectoryWidth;
        trajectoryLine.endWidth = trajectoryWidth;
        trajectoryLine.positionCount = 0;
        
        // Set material
        if (trajectoryMaterial != null)
        {
            trajectoryLine.material = trajectoryMaterial;
        }
        else
        {
            // Create a default unlit material
            trajectoryLine.material = new Material(Shader.Find("Sprites/Default"));
        }
        
        trajectoryLine.startColor = trajectoryColor;
        trajectoryLine.endColor = trajectoryColor;
        
        // Disable to cast/receive shadows
        trajectoryLine.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off;
        trajectoryLine.receiveShadows = false;
    }
    
    void Update()
    {
        // Complete each request on Unity's main thread before acknowledging it.
        MainThreadRequest request;
        while (pendingRequests.TryDequeue(out request))
        {
            try
            {
                if (request.getHighestPoint)
                {
                    Vector3 highest = GetHighestPoint();
                    request.response = JsonUtility.ToJson(new CommandResponse
                    {
                        status = "success",
                        message = "Highest point calculated",
                        request_id = request.requestId,
                        x = highest.x,
                        y = highest.y,
                        z = highest.z
                    });
                    continue;
                }

                orthographicCamera.transform.position = request.position;
                if (showTrajectory)
                    AddTrajectoryPoint(request.position);

                string dataFile = null;
                if (request.exportTerrain)
                    dataFile = ExportTerrainData(request.requestId);

                request.response = JsonUtility.ToJson(new CommandResponse
                {
                    status = "success",
                    message = request.exportTerrain ? "Move and export completed" : "Camera move completed",
                    request_id = request.requestId,
                    data_file = dataFile
                });
            }
            catch (System.Exception e)
            {
                request.response = ErrorResponse(request.requestId, e.Message);
            }
            finally
            {
                request.completed.Set();
            }
        }
    }
    
    void AddTrajectoryPoint(Vector3 point)
    {
        trajectoryPoints.Add(point);
        trajectoryLine.positionCount = trajectoryPoints.Count;
        trajectoryLine.SetPosition(trajectoryPoints.Count - 1, point);
    }
    
    // Public method to clear the trajectory
    public void ClearTrajectory()
    {
        trajectoryPoints.Clear();
        trajectoryLine.positionCount = 0;
    }
    
    void StartServer()
    {
        isRunning = true;
        serverThread = new Thread(new ThreadStart(ServerLoop));
        serverThread.IsBackground = true;
        serverThread.Start();
        Debug.Log($"Server started on port {port}");
    }
    
    void ServerLoop()
    {
        server = new TcpListener(IPAddress.Parse("127.0.0.1"), port);
        server.Start();
        
        while (isRunning)
        {
            try
            {
                TcpClient client = server.AcceptTcpClient();
                HandleClient(client);
            }
            catch (System.Exception e)
            {
                if (isRunning)
                    Debug.LogError("Server error: " + e.Message);
            }
        }
    }
    
    void HandleClient(TcpClient client)
    {
        using (client)
        using (NetworkStream stream = client.GetStream())
        using (StreamReader reader = new StreamReader(stream, Encoding.UTF8, false, 4096, true))
        {
            string message = reader.ReadToEnd();
            Debug.Log("Received: " + message);
            string response = ProcessCommand(message);
            byte[] responseBytes = Encoding.UTF8.GetBytes(response);
            stream.Write(responseBytes, 0, responseBytes.Length);
        }
    }
    
    string ProcessCommand(string message)
    {
        try
        {
            CommandData cmd = JsonUtility.FromJson<CommandData>(message);
            
            switch (cmd.command)
            {
                case "move_camera":
                    return ExecuteOnMainThread(cmd, false);
                    
                case "move_and_export":
                    return ExecuteOnMainThread(cmd, true);

                case "get_highest_point":
                    return GetHighestPointOnMainThread(cmd);
                
                case "clear_trajectory":
                    ClearTrajectory();
                    return "{\"status\":\"success\",\"message\":\"Trajectory cleared\"}";

                default:
                    return "{\"status\":\"error\",\"message\":\"Unknown command\"}";
            }
        }
        catch (System.Exception e)
        {
            return ErrorResponse(null, e.Message);
        }
    }

    string ExecuteOnMainThread(CommandData cmd, bool exportTerrain)
    {
        if (string.IsNullOrEmpty(cmd.request_id))
            return ErrorResponse(null, "request_id is required");

        MainThreadRequest request = new MainThreadRequest
        {
            requestId = cmd.request_id,
            position = new Vector3(cmd.x, cmd.y, cmd.z),
            exportTerrain = exportTerrain
        };
        pendingRequests.Enqueue(request);

        if (!request.completed.Wait(30000))
            return ErrorResponse(cmd.request_id, "Timed out waiting for Unity main thread");
        return request.response;
    }

    string GetHighestPointOnMainThread(CommandData cmd)
    {
        if (string.IsNullOrEmpty(cmd.request_id))
            return ErrorResponse(null, "request_id is required");

        MainThreadRequest request = new MainThreadRequest
        {
            requestId = cmd.request_id,
            getHighestPoint = true
        };
        pendingRequests.Enqueue(request);

        if (!request.completed.Wait(30000))
            return ErrorResponse(cmd.request_id, "Timed out waiting for Unity main thread");
        return request.response;
    }

    string ErrorResponse(string requestId, string message)
    {
        return JsonUtility.ToJson(new CommandResponse
        {
            status = "error",
            message = message,
            request_id = requestId
        });
    }
    
    Vector3 GetHighestPoint()
    {
        if (terrain == null)
        {
            Debug.LogError("Terrain reference is null");
            return Vector3.zero;
        }
        
        UnityEngine.TerrainData terrainData = terrain.terrainData;
        Vector3 terrainPos = terrain.transform.position;
        
        int heightmapWidth = terrainData.heightmapResolution;
        int heightmapHeight = terrainData.heightmapResolution;
        
        float maxHeight = float.MinValue;
        int maxHeightIndexX = 0;
        int maxHeightIndexZ = 0;
        
        for (int z = 0; z < heightmapHeight; z++)
        {
            for (int x = 0; x < heightmapWidth; x++)
            {
                float height = terrainData.GetHeight(x, z);
                
                if (height > maxHeight)
                {
                    maxHeight = height;
                    maxHeightIndexX = x;
                    maxHeightIndexZ = z;
                }
            }
        }
        
        float worldX = terrainPos.x + (maxHeightIndexX / (float)(heightmapWidth - 1)) * terrainData.size.x;
        float worldZ = terrainPos.z + (maxHeightIndexZ / (float)(heightmapHeight - 1)) * terrainData.size.z;
        float worldY = terrainPos.y + maxHeight;
        
        return new Vector3(worldX, worldY, worldZ);
    }
    
    public string ExportTerrainData(string requestId)
    {
        float camHeight = orthographicCamera.orthographicSize;
        float camWidth = camHeight * orthographicCamera.aspect;
        Vector3 camPos = orthographicCamera.transform.position;
        
        float minX = camPos.x - camWidth;
        float maxX = camPos.x + camWidth;
        float minZ = camPos.z - camHeight;
        float maxZ = camPos.z + camHeight;
        
        float[] xCoords = new float[resolution];
        float[] yCoords = new float[resolution];
        float[][] zHeights = new float[resolution][];
        
        for (int j = 0; j < resolution; j++)
        {
            xCoords[j] = Mathf.Lerp(minX, maxX, j / (float)(resolution - 1));
        }
        
        for (int i = 0; i < resolution; i++)
        {
            yCoords[i] = Mathf.Lerp(minZ, maxZ, i / (float)(resolution - 1));
        }
        
        for (int i = 0; i < resolution; i++)
        {
            zHeights[i] = new float[resolution];
            
            for (int j = 0; j < resolution; j++)
            {
                float x = xCoords[j];
                float z = yCoords[i];
                zHeights[i][j] = SampleTerrainHeight(x, z);
            }
        }
        
        return ExportToJSON(xCoords, yCoords, zHeights, requestId);
    }
    
    float SampleTerrainHeight(float worldX, float worldZ)
    {
        if (terrain == null)
        {
            RaycastHit hit;
            Vector3 rayOrigin = new Vector3(worldX, orthographicCamera.transform.position.y + 100, worldZ);
            
            if (Physics.Raycast(rayOrigin, Vector3.down, out hit, Mathf.Infinity))
            {
                return hit.point.y;
            }
            return 0f;
        }
        else
        {
            return terrain.SampleHeight(new Vector3(worldX, 0, worldZ));
        }
    }
    
    string ExportToJSON(float[] xCoords, float[] yCoords, float[][] zHeights, string requestId)
    {
        StringBuilder json = new StringBuilder();
        json.Append("{");
        
        json.Append("\"x\":[");
        for (int i = 0; i < xCoords.Length; i++)
        {
            json.Append(xCoords[i].ToString("F6"));
            if (i < xCoords.Length - 1) json.Append(",");
        }
        json.Append("],");
        
        json.Append("\"y\":[");
        for (int i = 0; i < yCoords.Length; i++)
        {
            json.Append(yCoords[i].ToString("F6"));
            if (i < yCoords.Length - 1) json.Append(",");
        }
        json.Append("],");
        
        json.Append("\"z\":[");
        for (int i = 0; i < zHeights.Length; i++)
        {
            json.Append("[");
            for (int j = 0; j < zHeights[i].Length; j++)
            {
                json.Append(zHeights[i][j].ToString("F6"));
                if (j < zHeights[i].Length - 1) json.Append(",");
            }
            json.Append("]");
            if (i < zHeights.Length - 1) json.Append(",");
        }
        json.Append("]");
        
        json.Append("}");
        
        string safeRequestId = requestId.Replace("/", "_").Replace("\\", "_");
        string filePath = Path.Combine(Application.dataPath, "terrain_data_" + safeRequestId + ".json");
        File.WriteAllText(filePath, json.ToString());
        Debug.Log("Terrain data exported to: " + filePath);
        return filePath;
    }
    
    void OnApplicationQuit()
    {
        isRunning = false;
        if (server != null)
            server.Stop();
        if (serverThread != null && serverThread.IsAlive)
            serverThread.Join(2000);
    }
}

[System.Serializable]
public class CommandData
{
    public string command;
    public string request_id;
    public float x;
    public float y;
    public float z;
}

class MainThreadRequest
{
    public string requestId;
    public Vector3 position;
    public bool exportTerrain;
    public bool getHighestPoint;
    public string response;
    public readonly ManualResetEventSlim completed = new ManualResetEventSlim(false);
}

[System.Serializable]
public class CommandResponse
{
    public string status;
    public string message;
    public string request_id;
    public string data_file;
    public float x;
    public float y;
    public float z;
}
