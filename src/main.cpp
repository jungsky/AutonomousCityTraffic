#include <glad/glad.h>
#include <GLFW/glfw3.h>

#include <learnopengl/camera.h>
#include <learnopengl/shader.h>

#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <queue>
#include <vector>

const unsigned int SCR_WIDTH = 1280;
const unsigned int SCR_HEIGHT = 720;
const float PI = 3.14159265f;
const float FIELD_LIMIT = 34.0f;
const float FIELD_SIZE = 74.0f;
const float BRANCH_POS = 18.0f;
const float BRANCH_HALF = 11.0f;
const float BRANCH_SPAN = BRANCH_HALF * 2.0f;
const float CORNER_LINK_CENTER = (BRANCH_POS + BRANCH_HALF) * 0.5f;
const float CORNER_LINK_LENGTH = BRANCH_POS - BRANCH_HALF + 0.4f;
const float LANE_OFFSET = 0.75f;

enum class CameraMode { Free = 1, Top = 2, Follow = 3 };
enum class SignalPhase { NorthSouthGreen, NorthSouthYellow, AllRedAfterNorthSouth, EastWestGreen, EastWestYellow, AllRedAfterEastWest };
enum class Axis { NorthSouth, EastWest };
enum class TravelDirection { East, West, North, South };
enum class TurnType { Left, Right };

struct RoadNode
{
    int id;
    glm::vec3 position;
};

struct Building
{
    glm::vec3 position;
    glm::vec3 scale;
    glm::vec3 color;
};

struct Intersection
{
    glm::vec3 center;
};

class RoadGraph
{
public:
    int addNode(const glm::vec3& position)
    {
        int id = static_cast<int>(nodes.size());
        nodes.push_back({ id, position });
        adjacency.push_back({});
        return id;
    }

    void addEdge(int a, int b)
    {
        adjacency[a].push_back(b);
        adjacency[b].push_back(a);
    }

    std::vector<int> bfsPath(int start, int goal) const
    {
        std::queue<int> q;
        std::vector<int> parent(nodes.size(), -1);
        std::vector<bool> visited(nodes.size(), false);
        q.push(start);
        visited[start] = true;

        while (!q.empty())
        {
            int cur = q.front();
            q.pop();
            if (cur == goal)
                break;

            for (int next : adjacency[cur])
            {
                if (!visited[next])
                {
                    visited[next] = true;
                    parent[next] = cur;
                    q.push(next);
                }
            }
        }

        std::vector<int> path;
        if (!visited[goal])
            return path;

        for (int at = goal; at != -1; at = parent[at])
            path.push_back(at);
        std::reverse(path.begin(), path.end());
        return path;
    }

    std::vector<RoadNode> nodes;
    std::vector<std::vector<int>> adjacency;
};

class TrafficController
{
public:
    void update(float dt)
    {
        timer += dt;
        if (timer < phaseDuration())
            return;

        timer = 0.0f;
        switch (phase)
        {
        case SignalPhase::NorthSouthGreen:
            phase = SignalPhase::NorthSouthYellow;
            break;
        case SignalPhase::NorthSouthYellow:
            phase = SignalPhase::AllRedAfterNorthSouth;
            break;
        case SignalPhase::AllRedAfterNorthSouth:
            phase = SignalPhase::EastWestGreen;
            break;
        case SignalPhase::EastWestGreen:
            phase = SignalPhase::EastWestYellow;
            break;
        case SignalPhase::EastWestYellow:
            phase = SignalPhase::AllRedAfterEastWest;
            break;
        case SignalPhase::AllRedAfterEastWest:
            phase = SignalPhase::NorthSouthGreen;
            break;
        }
    }

    bool canEnter(Axis axis) const
    {
        if (axis == Axis::NorthSouth)
            return phase == SignalPhase::NorthSouthGreen;
        return phase == SignalPhase::EastWestGreen;
    }

    bool canRightTurn(Axis axis) const
    {
        // A separate right-turn arrow follows the same road group as the straight green.
        // Yellow/all-red phases turn the arrow off so cars wait at the stop line.
        return canEnter(axis);
    }

    glm::vec3 signalColor(Axis axis) const
    {
        if (canEnter(axis))
            return glm::vec3(0.05f, 1.0f, 0.10f);

        bool yellow = (axis == Axis::NorthSouth && phase == SignalPhase::NorthSouthYellow) ||
                      (axis == Axis::EastWest && phase == SignalPhase::EastWestYellow);
        if (yellow)
            return glm::vec3(1.0f, 0.82f, 0.08f);

        return glm::vec3(1.0f, 0.04f, 0.03f);
    }

    SignalPhase phase = SignalPhase::NorthSouthGreen;
    float timer = 0.0f;
    float greenDuration = 14.0f;
    float yellowDuration = 3.0f;
    float allRedDuration = 1.2f;

private:
    float phaseDuration() const
    {
        if (phase == SignalPhase::NorthSouthYellow || phase == SignalPhase::EastWestYellow)
            return yellowDuration;
        if (phase == SignalPhase::AllRedAfterNorthSouth || phase == SignalPhase::AllRedAfterEastWest)
            return allRedDuration;
        return greenDuration;
    }
};

struct Vehicle
{
    glm::vec3 position = glm::vec3(0.0f);
    glm::vec3 color = glm::vec3(1.0f);
    TravelDirection direction = TravelDirection::East;
    float maxSpeed = 4.0f;
    float currentSpeed = 0.0f;
    float rotationY = 0.0f;
    std::vector<glm::vec3> turnPoints;
    std::vector<TurnType> turnTypes;
    int nextTurnIndex = 0;

    void reset(float stagger = 0.0f)
    {
        currentSpeed = maxSpeed * 0.55f;
        const float start = FIELD_LIMIT - std::min(stagger, FIELD_LIMIT * 0.45f);
        switch (direction)
        {
        case TravelDirection::East:
            position = glm::vec3(-start, 0.05f, LANE_OFFSET);
            rotationY = 0.0f;
            break;
        case TravelDirection::West:
            position = glm::vec3(start, 0.05f, -LANE_OFFSET);
            rotationY = PI;
            break;
        case TravelDirection::South:
            position = glm::vec3(-LANE_OFFSET, 0.05f, -start);
            rotationY = -PI * 0.5f;
            break;
        case TravelDirection::North:
            position = glm::vec3(LANE_OFFSET, 0.05f, start);
            rotationY = PI * 0.5f;
            break;
        }
        nextTurnIndex = 0;
    }

    void update(float dt, const TrafficController& traffic, const std::vector<Intersection>& intersections, const std::vector<Vehicle>& vehicles)
    {
        glm::vec3 dir = forward();
        Axis axis = movementAxis();
        float desiredSpeed = maxSpeed;
        TurnType upcomingTurn = TurnType::Left;
        bool hasTurnAhead = findTurnAhead(upcomingTurn);

        if (hasTurnAhead && upcomingTurn == TurnType::Right && !traffic.canRightTurn(axis))
            desiredSpeed = 0.0f;
        else if (!hasTurnAhead && mustStopForSignal(traffic, intersections, axis))
            desiredSpeed = 0.0f;

        for (const Vehicle& other : vehicles)
        {
            if (&other == this)
                continue;

            glm::vec3 toOther = other.position - position;
            float along = glm::dot(toOther, dir);
            float lateral = glm::length(toOther - dir * along);

            if (along > 0.0f && along < 2.7f && lateral < 0.62f)
                desiredSpeed = std::min(desiredSpeed, along < 1.25f ? maxSpeed * 0.10f : maxSpeed * 0.50f);
        }

        float response = desiredSpeed > currentSpeed ? 3.2f : 7.5f;
        currentSpeed += (desiredSpeed - currentSpeed) * std::min(1.0f, response * dt);
        position += dir * currentSpeed * dt;
        applyTurnIfNeeded(traffic);
        wrapAtFieldEdge();
    }

    glm::vec3 forward() const
    {
        switch (direction)
        {
        case TravelDirection::East:
            return glm::vec3(1.0f, 0.0f, 0.0f);
        case TravelDirection::West:
            return glm::vec3(-1.0f, 0.0f, 0.0f);
        case TravelDirection::South:
            return glm::vec3(0.0f, 0.0f, 1.0f);
        case TravelDirection::North:
            return glm::vec3(0.0f, 0.0f, -1.0f);
        }
        return glm::vec3(1.0f, 0.0f, 0.0f);
    }

private:
    Axis movementAxis() const
    {
        return direction == TravelDirection::East || direction == TravelDirection::West ? Axis::EastWest : Axis::NorthSouth;
    }

    bool findTurnAhead(TurnType& turn) const
    {
        if (nextTurnIndex >= static_cast<int>(turnPoints.size()))
            return false;

        glm::vec3 point = turnPoints[nextTurnIndex];
        glm::vec3 dir = forward();
        glm::vec3 toPoint = point - position;
        float along = glm::dot(toPoint, dir);
        float lateral = glm::length(toPoint - dir * along);

        if (along > 0.0f && along < 8.0f && lateral < 1.35f)
        {
            turn = turnTypes[nextTurnIndex];
            return true;
        }
        return false;
    }

    void applyTurnIfNeeded(const TrafficController& traffic)
    {
        if (nextTurnIndex >= static_cast<int>(turnPoints.size()))
            return;

        glm::vec3 point = turnPoints[nextTurnIndex];
        glm::vec3 toPoint = point - position;
        if (glm::length(glm::vec2(toPoint.x, toPoint.z)) > 1.20f)
            return;

        TurnType turn = turnTypes[nextTurnIndex];
        Axis axis = movementAxis();
        if (turn == TurnType::Right && !traffic.canRightTurn(axis))
            return;

        direction = turn == TurnType::Right ? rightOf(direction) : leftOf(direction);
        snapToLane(point);
        nextTurnIndex = (nextTurnIndex + 1) % static_cast<int>(turnPoints.size());
    }

    TravelDirection rightOf(TravelDirection d) const
    {
        if (d == TravelDirection::East) return TravelDirection::South;
        if (d == TravelDirection::West) return TravelDirection::North;
        if (d == TravelDirection::South) return TravelDirection::West;
        return TravelDirection::East;
    }

    TravelDirection leftOf(TravelDirection d) const
    {
        if (d == TravelDirection::East) return TravelDirection::North;
        if (d == TravelDirection::West) return TravelDirection::South;
        if (d == TravelDirection::South) return TravelDirection::East;
        return TravelDirection::West;
    }

    void snapToLane(const glm::vec3& center)
    {
        switch (direction)
        {
        case TravelDirection::East:
            position = glm::vec3(center.x + 0.45f, 0.05f, center.z + LANE_OFFSET);
            rotationY = 0.0f;
            break;
        case TravelDirection::West:
            position = glm::vec3(center.x - 0.45f, 0.05f, center.z - LANE_OFFSET);
            rotationY = PI;
            break;
        case TravelDirection::South:
            position = glm::vec3(center.x - LANE_OFFSET, 0.05f, center.z + 0.45f);
            rotationY = -PI * 0.5f;
            break;
        case TravelDirection::North:
            position = glm::vec3(center.x + LANE_OFFSET, 0.05f, center.z - 0.45f);
            rotationY = PI * 0.5f;
            break;
        }
    }

    bool mustStopForSignal(const TrafficController& traffic, const std::vector<Intersection>& intersections, Axis axis) const
    {
        if (traffic.canEnter(axis))
            return false;

        const float stopDistance = 4.6f;
        const float stopLine = 2.35f;

        for (const Intersection& intersection : intersections)
        {
            glm::vec3 c = intersection.center;

            if (axis == Axis::EastWest && std::abs(position.z - c.z) < 1.35f)
            {
                if (direction == TravelDirection::East)
                {
                    float line = c.x - stopLine;
                    if (position.x < line && line - position.x < stopDistance)
                        return true;
                }
                if (direction == TravelDirection::West)
                {
                    float line = c.x + stopLine;
                    if (position.x > line && position.x - line < stopDistance)
                        return true;
                }
            }

            if (axis == Axis::NorthSouth && std::abs(position.x - c.x) < 1.35f)
            {
                if (direction == TravelDirection::South)
                {
                    float line = c.z - stopLine;
                    if (position.z < line && line - position.z < stopDistance)
                        return true;
                }
                if (direction == TravelDirection::North)
                {
                    float line = c.z + stopLine;
                    if (position.z > line && position.z - line < stopDistance)
                        return true;
                }
            }
        }

        return false;
    }

    void wrapAtFieldEdge()
    {
        const float margin = 1.2f;
        switch (direction)
        {
        case TravelDirection::East:
            if (position.x > FIELD_LIMIT + margin)
                position = glm::vec3(-FIELD_LIMIT - margin, 0.05f, LANE_OFFSET);
            break;
        case TravelDirection::West:
            if (position.x < -FIELD_LIMIT - margin)
                position = glm::vec3(FIELD_LIMIT + margin, 0.05f, -LANE_OFFSET);
            break;
        case TravelDirection::South:
            if (position.z > FIELD_LIMIT + margin)
                position = glm::vec3(-LANE_OFFSET, 0.05f, -FIELD_LIMIT - margin);
            break;
        case TravelDirection::North:
            if (position.z < -FIELD_LIMIT - margin)
                position = glm::vec3(LANE_OFFSET, 0.05f, FIELD_LIMIT + margin);
            break;
        }
    }
};

Camera camera(glm::vec3(0.0f, 12.0f, 24.0f));
CameraMode cameraMode = CameraMode::Free;
bool firstMouse = true;
bool paused = false;
bool nightMode = false;
float lastX = SCR_WIDTH * 0.5f;
float lastY = SCR_HEIGHT * 0.5f;
float deltaTime = 0.0f;
float lastFrame = 0.0f;
float sunAngle = 70.0f;
bool keySpacePressed = false;
bool keyRPressed = false;
bool keyNPressed = false;

void framebuffer_size_callback(GLFWwindow* window, int width, int height);
void mouse_callback(GLFWwindow* window, double xpos, double ypos);
void scroll_callback(GLFWwindow* window, double xoffset, double yoffset);
void processInput(GLFWwindow* window, std::vector<Vehicle>& vehicles);
unsigned int createCubeVAO();
glm::mat4 calculateViewMatrix(const std::vector<Vehicle>& vehicles);
glm::vec3 calculateSunPosition();
glm::vec3 calculateMoonPosition();
bool isDaytime();
float daylightFactor();
glm::vec3 skyColor();
glm::vec3 nearestStreetLightPosition(const glm::vec3& position, const std::vector<glm::vec3>& streetLights);
glm::vec3 blendedShadowLight(const glm::vec3& position, const glm::vec3& sunPosition, const std::vector<glm::vec3>& streetLights);
float shadowAlphaScale();
glm::vec3 shadowDirection(const glm::vec3& lightPosition, const glm::vec3& objectPosition);
float shadowLength(const glm::vec3& sunPosition, float objectHeight);
void drawCube(Shader& shader, unsigned int cubeVAO, const glm::vec3& position, const glm::vec3& scale,
              const glm::vec3& color, float rotationY = 0.0f, bool lighting = true, float alpha = 1.0f);
void drawRoadSystem(Shader& shader, unsigned int cubeVAO);
void drawBuilding(Shader& shader, unsigned int cubeVAO, const Building& building, bool night);
void drawTrafficLights(Shader& shader, unsigned int cubeVAO, const TrafficController& traffic, const std::vector<Intersection>& intersections);
void drawVehicle(Shader& shader, unsigned int cubeVAO, const Vehicle& car, bool lightsOn);
void drawGradientShadow(Shader& shader, unsigned int cubeVAO, const glm::vec3& basePosition, const glm::vec3& baseScale,
                        float objectHeight, float rotationY, const glm::vec3& sunPosition, float alphaScale = 1.0f);
void drawSun(Shader& shader, unsigned int cubeVAO, const glm::vec3& sunPosition);
void drawMoon(Shader& shader, unsigned int cubeVAO, const glm::vec3& moonPosition);
void drawStreetLight(Shader& shader, unsigned int cubeVAO, const glm::vec3& position, bool lightsOn);
void drawPark(Shader& shader, unsigned int cubeVAO, const glm::vec3& center, bool lightsOn);

int main()
{
    glfwInit();
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);

    GLFWwindow* window = glfwCreateWindow(SCR_WIDTH, SCR_HEIGHT, "Autonomous City Traffic Simulator", nullptr, nullptr);
    if (window == nullptr)
    {
        std::cout << "Failed to create GLFW window\n";
        glfwTerminate();
        return -1;
    }

    glfwMakeContextCurrent(window);
    glfwSetFramebufferSizeCallback(window, framebuffer_size_callback);
    glfwSetCursorPosCallback(window, mouse_callback);
    glfwSetScrollCallback(window, scroll_callback);
    glfwSetInputMode(window, GLFW_CURSOR, GLFW_CURSOR_DISABLED);

    if (!gladLoadGLLoader((GLADloadproc)glfwGetProcAddress))
    {
        std::cout << "Failed to initialize GLAD\n";
        return -1;
    }

    glEnable(GL_DEPTH_TEST);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

    Shader shader("shader/basic.vs", "shader/basic.fs");
    unsigned int cubeVAO = createCubeVAO();

    RoadGraph graph;
    int west = graph.addNode(glm::vec3(-FIELD_LIMIT, 0.05f, 0.0f));
    int center = graph.addNode(glm::vec3(0.0f, 0.05f, 0.0f));
    int east = graph.addNode(glm::vec3(FIELD_LIMIT, 0.05f, 0.0f));
    int north = graph.addNode(glm::vec3(0.0f, 0.05f, -FIELD_LIMIT));
    int south = graph.addNode(glm::vec3(0.0f, 0.05f, FIELD_LIMIT));
    graph.addEdge(west, center);
    graph.addEdge(center, east);
    graph.addEdge(north, center);
    graph.addEdge(center, south);
    std::vector<int> examplePath = graph.bfsPath(west, east);

    TrafficController traffic;
    std::vector<Intersection> intersections = {
        { glm::vec3(-BRANCH_POS, 0.05f, 0.0f) },
        { glm::vec3(  0.0f, 0.05f,-BRANCH_POS) },
        { glm::vec3(  0.0f, 0.05f, 0.0f) },
        { glm::vec3( BRANCH_POS, 0.05f, 0.0f) },
        { glm::vec3(  0.0f, 0.05f, BRANCH_POS) }
    };

    std::vector<Vehicle> vehicles = {
        { {}, glm::vec3(0.95f, 0.12f, 0.08f), TravelDirection::East, 4.4f, 0.0f, 0.0f,
          { glm::vec3(0.0f, 0.05f, 0.0f), glm::vec3(0.0f, 0.05f, -BRANCH_POS),
            glm::vec3(BRANCH_POS, 0.05f, -BRANCH_POS), glm::vec3(BRANCH_POS, 0.05f, 0.0f) },
          { TurnType::Left, TurnType::Right, TurnType::Right, TurnType::Left } },
        { {}, glm::vec3(0.10f, 0.28f, 0.95f), TravelDirection::West, 4.0f, 0.0f, 0.0f,
          { glm::vec3(BRANCH_POS, 0.05f, 0.0f), glm::vec3(BRANCH_POS, 0.05f, -BRANCH_POS),
            glm::vec3(0.0f, 0.05f, -BRANCH_POS), glm::vec3(0.0f, 0.05f, 0.0f) },
          { TurnType::Right, TurnType::Left, TurnType::Left, TurnType::Right } },
        { {}, glm::vec3(1.0f, 0.78f, 0.12f), TravelDirection::South, 3.8f, 0.0f, 0.0f,
          { glm::vec3(0.0f, 0.05f, BRANCH_POS), glm::vec3(BRANCH_POS, 0.05f, BRANCH_POS),
            glm::vec3(BRANCH_POS, 0.05f, 0.0f), glm::vec3(0.0f, 0.05f, 0.0f) },
          { TurnType::Left, TurnType::Left, TurnType::Left, TurnType::Right } },
        { {}, glm::vec3(0.75f, 0.16f, 0.90f), TravelDirection::North, 3.7f, 0.0f, 0.0f,
          { glm::vec3(0.0f, 0.05f, -BRANCH_POS), glm::vec3(-BRANCH_POS, 0.05f, -BRANCH_POS),
            glm::vec3(-BRANCH_POS, 0.05f, 0.0f), glm::vec3(0.0f, 0.05f, 0.0f) },
          { TurnType::Left, TurnType::Left, TurnType::Left, TurnType::Right } },
        { {}, glm::vec3(0.10f, 0.75f, 0.45f), TravelDirection::East, 3.7f, 0.0f, 0.0f,
          { glm::vec3(-BRANCH_POS, 0.05f, 0.0f), glm::vec3(-BRANCH_POS, 0.05f, BRANCH_POS),
            glm::vec3(0.0f, 0.05f, BRANCH_POS), glm::vec3(0.0f, 0.05f, 0.0f) },
          { TurnType::Right, TurnType::Left, TurnType::Left, TurnType::Right } },
        { {}, glm::vec3(0.95f, 0.48f, 0.15f), TravelDirection::East, 3.4f, 0.0f, 0.0f,
          { glm::vec3(-BRANCH_POS, 0.05f, 0.0f), glm::vec3(-BRANCH_POS, 0.05f, BRANCH_POS),
            glm::vec3(0.0f, 0.05f, BRANCH_POS), glm::vec3(0.0f, 0.05f, 0.0f) },
          { TurnType::Right, TurnType::Left, TurnType::Left, TurnType::Right } }
    };

    for (int i = 0; i < static_cast<int>(vehicles.size()); ++i)
        vehicles[i].reset(static_cast<float>(i % 3) * 7.0f);

    std::vector<Building> buildings = {
        { glm::vec3(-18.0f, 2.0f, -18.0f), glm::vec3(3.2f, 4.0f, 3.2f), glm::vec3(0.55f, 0.60f, 0.68f) },
        { glm::vec3(-8.0f, 3.0f, -18.0f), glm::vec3(4.0f, 6.0f, 3.0f), glm::vec3(0.68f, 0.54f, 0.48f) },
        { glm::vec3(8.0f, 2.4f, -18.0f), glm::vec3(3.2f, 4.8f, 3.2f), glm::vec3(0.45f, 0.52f, 0.60f) },
        { glm::vec3(18.0f, 3.6f, -8.0f), glm::vec3(3.4f, 7.2f, 4.2f), glm::vec3(0.60f, 0.56f, 0.46f) },
        { glm::vec3(-18.0f, 2.8f, 8.0f), glm::vec3(3.0f, 5.6f, 4.0f), glm::vec3(0.50f, 0.62f, 0.56f) },
        { glm::vec3(18.0f, 2.2f, 18.0f), glm::vec3(4.0f, 4.4f, 4.0f), glm::vec3(0.70f, 0.66f, 0.55f) },
        { glm::vec3(8.0f, 3.2f, 18.0f), glm::vec3(3.0f, 6.4f, 3.4f), glm::vec3(0.47f, 0.49f, 0.58f) },
        { glm::vec3(-8.0f, 2.6f, 18.0f), glm::vec3(4.2f, 5.2f, 3.2f), glm::vec3(0.62f, 0.48f, 0.52f) },
    };

    std::vector<glm::vec3> streetLightPositions = {
        glm::vec3(-30.0f, 0.0f, 1.9f), glm::vec3(-22.0f, 0.0f, -1.9f), glm::vec3(-14.0f, 0.0f, 1.9f),
        glm::vec3(-6.0f, 0.0f, -1.9f), glm::vec3(6.0f, 0.0f, 1.9f), glm::vec3(14.0f, 0.0f, -1.9f),
        glm::vec3(22.0f, 0.0f, 1.9f), glm::vec3(30.0f, 0.0f, -1.9f),
        glm::vec3(-1.9f, 0.0f, -30.0f), glm::vec3(1.9f, 0.0f, -22.0f), glm::vec3(-1.9f, 0.0f, -14.0f),
        glm::vec3(1.9f, 0.0f, -6.0f), glm::vec3(-1.9f, 0.0f, 6.0f), glm::vec3(1.9f, 0.0f, 14.0f),
        glm::vec3(-1.9f, 0.0f, 22.0f), glm::vec3(1.9f, 0.0f, 30.0f),
        glm::vec3(-BRANCH_POS, 0.0f, -10.0f), glm::vec3(BRANCH_POS, 0.0f, -10.0f),
        glm::vec3(-BRANCH_POS, 0.0f, 10.0f), glm::vec3(BRANCH_POS, 0.0f, 10.0f),
        glm::vec3(-10.0f, 0.0f, -BRANCH_POS), glm::vec3(10.0f, 0.0f, -BRANCH_POS),
        glm::vec3(-10.0f, 0.0f, BRANCH_POS), glm::vec3(10.0f, 0.0f, BRANCH_POS),
        glm::vec3(-CORNER_LINK_CENTER, 0.0f, -BRANCH_POS), glm::vec3(CORNER_LINK_CENTER, 0.0f, -BRANCH_POS),
        glm::vec3(-CORNER_LINK_CENTER, 0.0f, BRANCH_POS), glm::vec3(CORNER_LINK_CENTER, 0.0f, BRANCH_POS),
        glm::vec3(-BRANCH_POS, 0.0f, -CORNER_LINK_CENTER), glm::vec3(BRANCH_POS, 0.0f, -CORNER_LINK_CENTER),
        glm::vec3(-BRANCH_POS, 0.0f, CORNER_LINK_CENTER), glm::vec3(BRANCH_POS, 0.0f, CORNER_LINK_CENTER)
    };

    while (!glfwWindowShouldClose(window))
    {
        float currentFrame = static_cast<float>(glfwGetTime());
        deltaTime = currentFrame - lastFrame;
        lastFrame = currentFrame;

        processInput(window, vehicles);

        if (!paused)
        {
            traffic.update(deltaTime);
            for (Vehicle& car : vehicles)
                car.update(deltaTime, traffic, intersections, vehicles);
        }

        glm::vec3 sunPosition = calculateSunPosition();
        glm::vec3 moonPosition = calculateMoonPosition();
        bool lightsOn = !isDaytime() || nightMode;
        float dayAmount = nightMode ? 0.0f : daylightFactor();
        glm::vec3 clearColor = skyColor();
        glClearColor(clearColor.r, clearColor.g, clearColor.b, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

        shader.use();
        glm::mat4 projection = glm::perspective(glm::radians(camera.Zoom), (float)SCR_WIDTH / (float)SCR_HEIGHT, 0.1f, 120.0f);
        glm::mat4 view = calculateViewMatrix(vehicles);
        glm::vec3 activeLight = dayAmount > 0.25f ? sunPosition : moonPosition;
        glm::vec3 lightColor = glm::mix(glm::vec3(0.36f, 0.42f, 0.66f), glm::vec3(1.0f, 0.96f, 0.80f), dayAmount);

        shader.setMat4("projection", projection);
        shader.setMat4("view", view);
        shader.setVec3("lightPos", activeLight);
        shader.setVec3("lightColor", lightColor);
        shader.setVec3("viewPos", camera.Position);

        drawCube(shader, cubeVAO, glm::vec3(0.0f, -0.08f, 0.0f), glm::vec3(FIELD_SIZE + 8.0f, 0.12f, FIELD_SIZE + 8.0f), glm::vec3(0.23f, 0.50f, 0.32f));
        drawRoadSystem(shader, cubeVAO);
        drawPark(shader, cubeVAO, glm::vec3(6.0f, 0.0f, 6.0f), lightsOn);
        drawPark(shader, cubeVAO, glm::vec3(6.0f, 0.0f, -6.0f), lightsOn);

        for (const Building& building : buildings)
        {
            glm::vec3 shadowLight = blendedShadowLight(building.position, sunPosition, streetLightPositions);
            drawGradientShadow(shader, cubeVAO, building.position, glm::vec3(building.scale.x * 1.1f, 0.02f, building.scale.z * 1.1f),
                               building.scale.y, 0.0f, shadowLight, shadowAlphaScale());
            drawBuilding(shader, cubeVAO, building, lightsOn);
        }

        drawTrafficLights(shader, cubeVAO, traffic, intersections);

        for (glm::vec3 p : streetLightPositions)
            drawStreetLight(shader, cubeVAO, p, lightsOn);

        for (const Vehicle& car : vehicles)
        {
            glm::vec3 carShadowLight = blendedShadowLight(car.position, sunPosition, streetLightPositions);
            drawGradientShadow(shader, cubeVAO, car.position, glm::vec3(1.5f, 0.015f, 0.95f), 0.65f, car.rotationY, carShadowLight, shadowAlphaScale());
            drawVehicle(shader, cubeVAO, car, lightsOn);
        }

        drawSun(shader, cubeVAO, sunPosition);
        drawMoon(shader, cubeVAO, moonPosition);

        glfwSwapBuffers(window);
        glfwPollEvents();
    }

    glfwTerminate();
    return 0;
}

glm::vec3 calculateSunPosition()
{
    float angle = glm::radians(sunAngle);
    float radius = 30.0f;
    return glm::vec3(std::cos(angle) * radius, std::sin(angle) * radius, -24.0f);
}

glm::vec3 calculateMoonPosition()
{
    float angle = glm::radians(sunAngle + 180.0f);
    float radius = 30.0f;
    return glm::vec3(std::cos(angle) * radius, std::sin(angle) * radius, -24.0f);
}

bool isDaytime()
{
    return sunAngle >= 30.0f && sunAngle <= 150.0f;
}

float daylightFactor()
{
    float height = std::sin(glm::radians(sunAngle));
    float t = std::clamp((height + 0.18f) / 0.58f, 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

glm::vec3 skyColor()
{
    glm::vec3 night(0.015f, 0.020f, 0.045f);
    glm::vec3 twilight(0.58f, 0.34f, 0.32f);
    glm::vec3 day(0.50f, 0.70f, 0.90f);

    float d = daylightFactor();
    if (d < 0.45f)
        return glm::mix(night, twilight, d / 0.45f);
    return glm::mix(twilight, day, (d - 0.45f) / 0.55f);
}

glm::vec3 nearestStreetLightPosition(const glm::vec3& position, const std::vector<glm::vec3>& streetLights)
{
    glm::vec3 best = glm::vec3(0.0f, 3.0f, 0.0f);
    float bestDistance = 100000.0f;
    for (const glm::vec3& light : streetLights)
    {
        float d = glm::length(glm::vec2(position.x - light.x, position.z - light.z));
        if (d < bestDistance)
        {
            bestDistance = d;
            best = light + glm::vec3(0.0f, 3.0f, 0.0f);
        }
    }
    return best;
}

glm::vec3 blendedShadowLight(const glm::vec3& position, const glm::vec3& sunPosition, const std::vector<glm::vec3>& streetLights)
{
    glm::vec3 lamp = nearestStreetLightPosition(position, streetLights);
    if (isDaytime())
        return sunPosition;

    float lampInfluence = 1.0f;
    if (sunAngle >= 0.0f && sunAngle < 30.0f)
        lampInfluence = 1.0f - sunAngle / 30.0f;
    else if (sunAngle > 150.0f && sunAngle <= 180.0f)
        lampInfluence = 1.0f - (180.0f - sunAngle) / 30.0f;

    lampInfluence = std::clamp(lampInfluence, 0.0f, 1.0f);
    float easedLamp = lampInfluence * lampInfluence * (3.0f - 2.0f * lampInfluence);
    return glm::mix(sunPosition, lamp, easedLamp * 0.55f);
}

float shadowAlphaScale()
{
    return 0.38f + 0.62f * daylightFactor();
}

glm::vec3 shadowDirection(const glm::vec3& lightPosition, const glm::vec3& objectPosition)
{
    glm::vec2 projected(objectPosition.x - lightPosition.x, objectPosition.z - lightPosition.z);
    if (glm::length(projected) < 0.001f)
        return glm::vec3(1.0f, 0.0f, 0.0f);
    projected = glm::normalize(projected);
    return glm::vec3(projected.x, 0.0f, projected.y);
}

float shadowLength(const glm::vec3& sunPosition, float objectHeight)
{
    float lowSunFactor = 1.0f - std::clamp(sunPosition.y / 30.0f, 0.0f, 1.0f);
    return objectHeight * (0.45f + lowSunFactor * 1.8f);
}

void drawRoadSystem(Shader& shader, unsigned int cubeVAO)
{
    glm::vec3 asphalt(0.055f, 0.058f, 0.062f);
    glm::vec3 sidewalk(0.43f, 0.43f, 0.40f);
    glm::vec3 yellow(0.95f, 0.84f, 0.20f);
    glm::vec3 white(0.92f, 0.92f, 0.86f);

    drawCube(shader, cubeVAO, glm::vec3(0.0f, 0.00f, 0.0f), glm::vec3(FIELD_SIZE, 0.08f, 3.2f), asphalt);
    drawCube(shader, cubeVAO, glm::vec3(0.0f, 0.01f, 0.0f), glm::vec3(3.2f, 0.08f, FIELD_SIZE), asphalt);
    drawCube(shader, cubeVAO, glm::vec3(0.0f, 0.02f, -BRANCH_POS), glm::vec3(BRANCH_SPAN, 0.08f, 3.2f), asphalt);
    drawCube(shader, cubeVAO, glm::vec3(0.0f, 0.02f, BRANCH_POS), glm::vec3(BRANCH_SPAN, 0.08f, 3.2f), asphalt);
    drawCube(shader, cubeVAO, glm::vec3(-BRANCH_POS, 0.02f, 0.0f), glm::vec3(3.2f, 0.08f, BRANCH_SPAN), asphalt);
    drawCube(shader, cubeVAO, glm::vec3(BRANCH_POS, 0.02f, 0.0f), glm::vec3(3.2f, 0.08f, BRANCH_SPAN), asphalt);

    for (float sx : { -1.0f, 1.0f })
    {
        for (float sz : { -1.0f, 1.0f })
        {
            drawCube(shader, cubeVAO, glm::vec3(sx * CORNER_LINK_CENTER, 0.025f, sz * BRANCH_POS), glm::vec3(CORNER_LINK_LENGTH, 0.08f, 3.2f), asphalt);
            drawCube(shader, cubeVAO, glm::vec3(sx * BRANCH_POS, 0.030f, sz * CORNER_LINK_CENTER), glm::vec3(3.2f, 0.08f, CORNER_LINK_LENGTH), asphalt);
        }
    }

    drawCube(shader, cubeVAO, glm::vec3(0.0f, 0.05f, 2.3f), glm::vec3(FIELD_SIZE, 0.10f, 0.55f), sidewalk);
    drawCube(shader, cubeVAO, glm::vec3(0.0f, 0.05f, -2.3f), glm::vec3(FIELD_SIZE, 0.10f, 0.55f), sidewalk);
    drawCube(shader, cubeVAO, glm::vec3(2.3f, 0.05f, 0.0f), glm::vec3(0.55f, 0.10f, FIELD_SIZE), sidewalk);
    drawCube(shader, cubeVAO, glm::vec3(-2.3f, 0.05f, 0.0f), glm::vec3(0.55f, 0.10f, FIELD_SIZE), sidewalk);

    for (float z : { -BRANCH_POS, BRANCH_POS })
    {
        drawCube(shader, cubeVAO, glm::vec3(0.0f, 0.055f, z + 2.3f), glm::vec3(BRANCH_SPAN + 1.0f, 0.10f, 0.55f), sidewalk);
        drawCube(shader, cubeVAO, glm::vec3(0.0f, 0.055f, z - 2.3f), glm::vec3(BRANCH_SPAN + 1.0f, 0.10f, 0.55f), sidewalk);
    }
    for (float x : { -BRANCH_POS, BRANCH_POS })
    {
        drawCube(shader, cubeVAO, glm::vec3(x + 2.3f, 0.055f, 0.0f), glm::vec3(0.55f, 0.10f, BRANCH_SPAN + 1.0f), sidewalk);
        drawCube(shader, cubeVAO, glm::vec3(x - 2.3f, 0.055f, 0.0f), glm::vec3(0.55f, 0.10f, BRANCH_SPAN + 1.0f), sidewalk);
    }
    for (float sx : { -1.0f, 1.0f })
    {
        for (float sz : { -1.0f, 1.0f })
        {
            drawCube(shader, cubeVAO, glm::vec3(sx * CORNER_LINK_CENTER, 0.056f, sz * (BRANCH_POS + 2.3f)), glm::vec3(CORNER_LINK_LENGTH + 0.4f, 0.10f, 0.45f), sidewalk);
            drawCube(shader, cubeVAO, glm::vec3(sx * (BRANCH_POS + 2.3f), 0.056f, sz * CORNER_LINK_CENTER), glm::vec3(0.45f, 0.10f, CORNER_LINK_LENGTH + 0.4f), sidewalk);
        }
    }

    for (float x = -FIELD_LIMIT; x <= FIELD_LIMIT; x += 5.0f)
        drawCube(shader, cubeVAO, glm::vec3(x, 0.10f, 0.0f), glm::vec3(2.2f, 0.025f, 0.08f), yellow, 0.0f, false);
    for (float z = -FIELD_LIMIT; z <= FIELD_LIMIT; z += 5.0f)
        drawCube(shader, cubeVAO, glm::vec3(0.0f, 0.11f, z), glm::vec3(0.08f, 0.025f, 2.2f), yellow, 0.0f, false);

    for (float x = -BRANCH_HALF + 1.0f; x <= BRANCH_HALF - 1.0f; x += 4.0f)
    {
        drawCube(shader, cubeVAO, glm::vec3(x, 0.10f, -BRANCH_POS), glm::vec3(1.7f, 0.025f, 0.08f), yellow, 0.0f, false);
        drawCube(shader, cubeVAO, glm::vec3(x, 0.10f, BRANCH_POS), glm::vec3(1.7f, 0.025f, 0.08f), yellow, 0.0f, false);
    }
    for (float z = -BRANCH_HALF + 1.0f; z <= BRANCH_HALF - 1.0f; z += 4.0f)
    {
        drawCube(shader, cubeVAO, glm::vec3(-BRANCH_POS, 0.10f, z), glm::vec3(0.08f, 0.025f, 1.7f), yellow, 0.0f, false);
        drawCube(shader, cubeVAO, glm::vec3(BRANCH_POS, 0.10f, z), glm::vec3(0.08f, 0.025f, 1.7f), yellow, 0.0f, false);
    }

    for (float sx : { -1.0f, 1.0f })
    {
        for (float sz : { -1.0f, 1.0f })
        {
            drawCube(shader, cubeVAO, glm::vec3(sx * CORNER_LINK_CENTER, 0.11f, sz * BRANCH_POS), glm::vec3(1.7f, 0.025f, 0.08f), yellow, 0.0f, false);
            drawCube(shader, cubeVAO, glm::vec3(sx * BRANCH_POS, 0.11f, sz * CORNER_LINK_CENTER), glm::vec3(0.08f, 0.025f, 1.7f), yellow, 0.0f, false);
        }
    }

    for (glm::vec3 c : { glm::vec3(-BRANCH_POS, 0.0f, 0.0f), glm::vec3(0.0f, 0.0f, -BRANCH_POS), glm::vec3(0.0f, 0.0f, 0.0f), glm::vec3(BRANCH_POS, 0.0f, 0.0f), glm::vec3(0.0f, 0.0f, BRANCH_POS) })
    {
        drawCube(shader, cubeVAO, c + glm::vec3(-2.35f, 0.13f, LANE_OFFSET), glm::vec3(0.12f, 0.025f, 1.1f), white, 0.0f, false);
        drawCube(shader, cubeVAO, c + glm::vec3(2.35f, 0.13f, -LANE_OFFSET), glm::vec3(0.12f, 0.025f, 1.1f), white, 0.0f, false);
        drawCube(shader, cubeVAO, c + glm::vec3(-LANE_OFFSET, 0.13f, -2.35f), glm::vec3(1.1f, 0.025f, 0.12f), white, 0.0f, false);
        drawCube(shader, cubeVAO, c + glm::vec3(LANE_OFFSET, 0.13f, 2.35f), glm::vec3(1.1f, 0.025f, 0.12f), white, 0.0f, false);

        for (float off : { -1.2f, -0.4f, 0.4f, 1.2f })
        {
            drawCube(shader, cubeVAO, c + glm::vec3(off, 0.14f, -3.35f), glm::vec3(0.34f, 0.025f, 1.35f), white, 0.0f, false);
            drawCube(shader, cubeVAO, c + glm::vec3(off, 0.14f, 3.35f), glm::vec3(0.34f, 0.025f, 1.35f), white, 0.0f, false);
            drawCube(shader, cubeVAO, c + glm::vec3(-3.35f, 0.14f, off), glm::vec3(1.35f, 0.025f, 0.34f), white, 0.0f, false);
            drawCube(shader, cubeVAO, c + glm::vec3(3.35f, 0.14f, off), glm::vec3(1.35f, 0.025f, 0.34f), white, 0.0f, false);
        }
    }
}

void drawBuilding(Shader& shader, unsigned int cubeVAO, const Building& b, bool night)
{
    drawCube(shader, cubeVAO, b.position, b.scale, b.color);
    drawCube(shader, cubeVAO, b.position + glm::vec3(0.0f, b.scale.y * 0.52f, 0.0f), glm::vec3(b.scale.x * 1.05f, 0.25f, b.scale.z * 1.05f), b.color * 0.55f);

    glm::vec3 windowColor = night ? glm::vec3(1.0f, 0.82f, 0.35f) : glm::vec3(0.55f, 0.75f, 0.90f);
    int rows = std::max(2, static_cast<int>(b.scale.y));
    for (int r = 0; r < rows; ++r)
    {
        float y = b.position.y - b.scale.y * 0.35f + r * 0.72f;
        for (float xOff : { -0.55f, 0.55f })
        {
            drawCube(shader, cubeVAO, glm::vec3(b.position.x + xOff, y, b.position.z - b.scale.z * 0.51f), glm::vec3(0.36f, 0.28f, 0.04f), windowColor, 0.0f, false);
            drawCube(shader, cubeVAO, glm::vec3(b.position.x - b.scale.x * 0.51f, y, b.position.z + xOff), glm::vec3(0.04f, 0.28f, 0.36f), windowColor, 0.0f, false);
        }
    }
}

void drawTrafficLights(Shader& shader, unsigned int cubeVAO, const TrafficController& traffic, const std::vector<Intersection>& intersections)
{
    auto rotatedOffset = [](const glm::vec3& offset, float yaw)
    {
        float s = std::sin(yaw);
        float c = std::cos(yaw);
        return glm::vec3(offset.x * c + offset.z * s, offset.y, -offset.x * s + offset.z * c);
    };

    for (const Intersection& intersection : intersections)
    {
        glm::vec3 c = intersection.center;
        drawCube(shader, cubeVAO, c + glm::vec3(0.0f, 1.7f, 0.0f), glm::vec3(0.20f, 3.4f, 0.20f), glm::vec3(0.08f));

        struct OverheadSignal { Axis axis; float yaw; };
        std::vector<OverheadSignal> signals = {
            { Axis::NorthSouth, 0.0f },
            { Axis::NorthSouth, PI },
            { Axis::EastWest, PI * 0.5f },
            { Axis::EastWest, -PI * 0.5f }
        };

        for (const OverheadSignal& signal : signals)
        {
            glm::vec3 armCenter = c + rotatedOffset(glm::vec3(0.0f, 3.25f, -1.35f), signal.yaw);
            glm::vec3 headPos = c + rotatedOffset(glm::vec3(0.0f, 3.05f, -2.65f), signal.yaw);
            drawCube(shader, cubeVAO, armCenter, glm::vec3(0.16f, 0.16f, 2.75f), glm::vec3(0.08f), signal.yaw);
            drawCube(shader, cubeVAO, headPos, glm::vec3(0.92f, 0.36f, 0.24f), glm::vec3(0.035f), signal.yaw);
            drawCube(shader, cubeVAO, headPos + rotatedOffset(glm::vec3(-0.22f, 0.02f, -0.13f), signal.yaw),
                     glm::vec3(0.23f, 0.23f, 0.08f), traffic.canEnter(signal.axis) ? glm::vec3(0.15f, 0.06f, 0.04f) : glm::vec3(1.0f, 0.02f, 0.02f), signal.yaw, false);
            drawCube(shader, cubeVAO, headPos + rotatedOffset(glm::vec3(0.22f, 0.02f, -0.13f), signal.yaw),
                     glm::vec3(0.23f, 0.23f, 0.08f), traffic.canEnter(signal.axis) ? glm::vec3(0.03f, 0.85f, 0.15f) : glm::vec3(0.03f, 0.12f, 0.04f), signal.yaw, false);
            drawCube(shader, cubeVAO, headPos + rotatedOffset(glm::vec3(0.48f, 0.02f, -0.13f), signal.yaw),
                     glm::vec3(0.18f, 0.18f, 0.08f), traffic.canRightTurn(signal.axis) ? glm::vec3(0.05f, 0.95f, 0.28f) : glm::vec3(0.03f, 0.10f, 0.04f), signal.yaw, false);
            drawCube(shader, cubeVAO, headPos + rotatedOffset(glm::vec3(0.57f, 0.02f, -0.13f), signal.yaw),
                     glm::vec3(0.10f, 0.06f, 0.08f), traffic.canRightTurn(signal.axis) ? glm::vec3(0.05f, 0.95f, 0.28f) : glm::vec3(0.03f, 0.10f, 0.04f), signal.yaw, false);
        }

        bool pedestriansCrossEastWestRoad = !traffic.canEnter(Axis::EastWest) && !traffic.canRightTurn(Axis::NorthSouth);
        bool pedestriansCrossNorthSouthRoad = !traffic.canEnter(Axis::NorthSouth) && !traffic.canRightTurn(Axis::EastWest);
        struct PedSignal
        {
            glm::vec3 position;
            float yaw;
            bool walk;
        };
        std::vector<PedSignal> pedSignals = {
            { c + glm::vec3(-3.7f, 0.0f, -3.7f), -PI * 0.25f, pedestriansCrossEastWestRoad },
            { c + glm::vec3( 3.7f, 0.0f, -3.7f),  PI * 0.25f, pedestriansCrossEastWestRoad },
            { c + glm::vec3(-3.7f, 0.0f,  3.7f), -PI * 0.75f, pedestriansCrossEastWestRoad },
            { c + glm::vec3( 3.7f, 0.0f,  3.7f),  PI * 0.75f, pedestriansCrossEastWestRoad },
            { c + glm::vec3(-3.7f, 0.0f, -2.6f), -PI * 0.50f, pedestriansCrossNorthSouthRoad },
            { c + glm::vec3( 3.7f, 0.0f,  2.6f),  PI * 0.50f, pedestriansCrossNorthSouthRoad }
        };

        for (const PedSignal& ped : pedSignals)
        {
            glm::vec3 p = ped.position;
            glm::vec3 face = rotatedOffset(glm::vec3(0.0f, 0.0f, -0.10f), ped.yaw);
            drawCube(shader, cubeVAO, p + glm::vec3(0.0f, 0.65f, 0.0f), glm::vec3(0.10f, 1.3f, 0.10f), glm::vec3(0.07f));
            drawCube(shader, cubeVAO, p + glm::vec3(0.0f, 1.35f, 0.0f), glm::vec3(0.35f, 0.28f, 0.18f), glm::vec3(0.035f), ped.yaw);
            drawCube(shader, cubeVAO, p + glm::vec3(0.0f, 1.38f, 0.0f) + face, glm::vec3(0.12f, 0.12f, 0.06f), ped.walk ? glm::vec3(0.02f, 0.7f, 0.20f) : glm::vec3(1.0f, 0.08f, 0.04f), ped.yaw, false);
        }
    }
}

void drawVehicle(Shader& shader, unsigned int cubeVAO, const Vehicle& car, bool lightsOn)
{
    auto localOffset = [](const glm::vec3& offset, float yaw)
    {
        float s = std::sin(yaw);
        float c = std::cos(yaw);
        return glm::vec3(offset.x * c + offset.z * s, offset.y, -offset.x * s + offset.z * c);
    };

    drawCube(shader, cubeVAO, car.position + glm::vec3(0.0f, 0.36f, 0.0f), glm::vec3(1.35f, 0.45f, 0.85f), car.color, car.rotationY);
    drawCube(shader, cubeVAO, car.position + localOffset(glm::vec3(-0.08f, 0.72f, 0.0f), car.rotationY), glm::vec3(0.76f, 0.34f, 0.62f), car.color * 0.70f + glm::vec3(0.16f), car.rotationY);
    glm::vec3 headlampColor = lightsOn ? glm::vec3(1.0f, 0.96f, 0.55f) : glm::vec3(0.20f, 0.18f, 0.10f);
    drawCube(shader, cubeVAO, car.position + localOffset(glm::vec3(0.72f, 0.48f, 0.24f), car.rotationY), glm::vec3(0.10f, 0.13f, 0.22f), headlampColor, car.rotationY, false);
    drawCube(shader, cubeVAO, car.position + localOffset(glm::vec3(0.72f, 0.48f, -0.24f), car.rotationY), glm::vec3(0.10f, 0.13f, 0.22f), headlampColor, car.rotationY, false);
    if (lightsOn)
    {
        drawCube(shader, cubeVAO, car.position + localOffset(glm::vec3(1.10f, 0.46f, 0.24f), car.rotationY), glm::vec3(0.55f, 0.045f, 0.16f), glm::vec3(1.0f, 0.90f, 0.34f), car.rotationY, false, 0.45f);
        drawCube(shader, cubeVAO, car.position + localOffset(glm::vec3(1.10f, 0.46f, -0.24f), car.rotationY), glm::vec3(0.55f, 0.045f, 0.16f), glm::vec3(1.0f, 0.90f, 0.34f), car.rotationY, false, 0.45f);
    }
    drawCube(shader, cubeVAO, car.position + localOffset(glm::vec3(-0.72f, 0.36f, 0.24f), car.rotationY), glm::vec3(0.10f, 0.12f, 0.20f), glm::vec3(0.8f, 0.04f, 0.03f), car.rotationY, false);
    drawCube(shader, cubeVAO, car.position + localOffset(glm::vec3(-0.72f, 0.36f, -0.24f), car.rotationY), glm::vec3(0.10f, 0.12f, 0.20f), glm::vec3(0.8f, 0.04f, 0.03f), car.rotationY, false);
}

void drawGradientShadow(Shader& shader, unsigned int cubeVAO, const glm::vec3& basePosition, const glm::vec3& baseScale,
                        float objectHeight, float rotationY, const glm::vec3& sunPosition, float alphaScale)
{
    glm::vec3 dir = shadowDirection(sunPosition, basePosition);
    float length = shadowLength(sunPosition, objectHeight);
    glm::vec3 nearColor(0.030f, 0.034f, 0.035f);
    glm::vec3 farColor(0.120f, 0.138f, 0.130f);

    glDepthMask(GL_FALSE);
    for (int i = 0; i < 14; ++i)
    {
        float t = static_cast<float>(i) / 13.0f;
        glm::vec3 color = nearColor * (1.0f - t) + farColor * t;
        float alpha = (0.16f * (1.0f - t) + 0.012f) * alphaScale;
        glm::vec3 pos = glm::vec3(basePosition.x, 0.120f + i * 0.001f, basePosition.z) + dir * (length * (0.10f + t * 0.90f));
        glm::vec3 scale = glm::vec3(baseScale.x * (1.10f + t * 0.25f), baseScale.y, baseScale.z * (1.05f + t * 0.95f));
        drawCube(shader, cubeVAO, pos, scale, color, rotationY, false, alpha);
    }
    glDepthMask(GL_TRUE);
}

void drawSun(Shader& shader, unsigned int cubeVAO, const glm::vec3& sunPosition)
{
    glDepthMask(GL_FALSE);
    drawCube(shader, cubeVAO, sunPosition, glm::vec3(4.8f), glm::vec3(1.0f, 0.76f, 0.18f), 0.0f, false, 0.10f);
    drawCube(shader, cubeVAO, sunPosition, glm::vec3(3.2f), glm::vec3(1.0f, 0.82f, 0.20f), 0.0f, false, 0.18f);
    drawCube(shader, cubeVAO, sunPosition, glm::vec3(1.25f), glm::vec3(1.0f, 0.90f, 0.36f), 0.0f, false, 1.0f);
    drawCube(shader, cubeVAO, sunPosition, glm::vec3(2.4f, 0.08f, 2.4f), glm::vec3(1.0f, 0.72f, 0.10f), 0.0f, false, 0.45f);
    drawCube(shader, cubeVAO, sunPosition, glm::vec3(0.08f, 2.4f, 2.4f), glm::vec3(1.0f, 0.72f, 0.10f), 0.0f, false, 0.45f);
    glDepthMask(GL_TRUE);
}

void drawMoon(Shader& shader, unsigned int cubeVAO, const glm::vec3& moonPosition)
{
    glDepthMask(GL_FALSE);
    drawCube(shader, cubeVAO, moonPosition, glm::vec3(2.4f), glm::vec3(0.55f, 0.62f, 0.86f), 0.0f, false, 0.13f);
    drawCube(shader, cubeVAO, moonPosition, glm::vec3(1.05f), glm::vec3(0.82f, 0.86f, 0.95f), 0.0f, false, 0.9f);
    drawCube(shader, cubeVAO, moonPosition + glm::vec3(0.28f, 0.18f, 0.02f), glm::vec3(0.82f), glm::vec3(0.015f, 0.020f, 0.040f), 0.0f, false, 0.8f);
    glDepthMask(GL_TRUE);
}

void drawStreetLight(Shader& shader, unsigned int cubeVAO, const glm::vec3& position, bool lightsOn)
{
    glm::vec3 lampColor = lightsOn ? glm::vec3(1.0f, 0.86f, 0.38f) : glm::vec3(0.38f, 0.36f, 0.28f);
    drawCube(shader, cubeVAO, position + glm::vec3(0.0f, 1.35f, 0.0f), glm::vec3(0.14f, 2.7f, 0.14f), glm::vec3(0.11f, 0.11f, 0.10f));
    drawCube(shader, cubeVAO, position + glm::vec3(0.0f, 2.75f, 0.0f), glm::vec3(0.55f, 0.18f, 0.42f), lampColor, 0.0f, false);
    if (lightsOn)
    {
        glDepthMask(GL_FALSE);
        drawCube(shader, cubeVAO, position + glm::vec3(0.0f, 2.50f, 0.0f), glm::vec3(1.00f, 0.05f, 0.75f), lampColor, 0.0f, false, 0.22f);
        drawCube(shader, cubeVAO, position + glm::vec3(0.0f, 2.18f, 0.0f), glm::vec3(1.85f, 0.04f, 1.35f), lampColor, 0.0f, false, 0.12f);
        drawCube(shader, cubeVAO, position + glm::vec3(0.0f, 1.72f, 0.0f), glm::vec3(2.85f, 0.035f, 2.10f), lampColor, 0.0f, false, 0.060f);
        drawCube(shader, cubeVAO, position + glm::vec3(0.0f, 0.16f, 0.0f), glm::vec3(3.80f, 0.025f, 2.80f), lampColor, 0.0f, false, 0.035f);
        glDepthMask(GL_TRUE);
    }
}

void drawPark(Shader& shader, unsigned int cubeVAO, const glm::vec3& center, bool lightsOn)
{
    drawCube(shader, cubeVAO, center + glm::vec3(0.0f, 0.02f, 0.0f), glm::vec3(8.5f, 0.08f, 7.0f), glm::vec3(0.18f, 0.46f, 0.24f));
    drawCube(shader, cubeVAO, center + glm::vec3(0.0f, 0.08f, 0.0f), glm::vec3(7.8f, 0.03f, 0.24f), glm::vec3(0.68f, 0.62f, 0.48f), 0.0f, false);
    drawCube(shader, cubeVAO, center + glm::vec3(0.0f, 0.09f, 0.0f), glm::vec3(0.24f, 0.03f, 6.4f), glm::vec3(0.68f, 0.62f, 0.48f), 0.0f, false);

    for (glm::vec3 t : { glm::vec3(-3.0f, 0.0f, -2.1f), glm::vec3(3.0f, 0.0f, -1.9f), glm::vec3(-2.4f, 0.0f, 2.2f), glm::vec3(2.6f, 0.0f, 2.0f) })
    {
        drawCube(shader, cubeVAO, center + t + glm::vec3(0.0f, 0.45f, 0.0f), glm::vec3(0.28f, 0.9f, 0.28f), glm::vec3(0.30f, 0.18f, 0.10f));
        drawCube(shader, cubeVAO, center + t + glm::vec3(0.0f, 1.25f, 0.0f), glm::vec3(1.0f, 1.0f, 1.0f), glm::vec3(0.08f, 0.38f, 0.14f));
    }

    for (glm::vec3 l : { glm::vec3(-3.6f, 0.0f, 0.0f), glm::vec3(3.6f, 0.0f, 0.0f), glm::vec3(0.0f, 0.0f, -2.8f), glm::vec3(0.0f, 0.0f, 2.8f) })
        drawStreetLight(shader, cubeVAO, center + l, lightsOn);
}

void processInput(GLFWwindow* window, std::vector<Vehicle>& vehicles)
{
    if (glfwGetKey(window, GLFW_KEY_ESCAPE) == GLFW_PRESS)
        glfwSetWindowShouldClose(window, true);

    if (cameraMode == CameraMode::Free)
    {
        if (glfwGetKey(window, GLFW_KEY_W) == GLFW_PRESS) camera.ProcessKeyboard(FORWARD, deltaTime);
        if (glfwGetKey(window, GLFW_KEY_S) == GLFW_PRESS) camera.ProcessKeyboard(BACKWARD, deltaTime);
        if (glfwGetKey(window, GLFW_KEY_A) == GLFW_PRESS) camera.ProcessKeyboard(LEFT, deltaTime);
        if (glfwGetKey(window, GLFW_KEY_D) == GLFW_PRESS) camera.ProcessKeyboard(RIGHT, deltaTime);
    }

    if (glfwGetKey(window, GLFW_KEY_LEFT) == GLFW_PRESS || glfwGetKey(window, GLFW_KEY_DOWN) == GLFW_PRESS)
        sunAngle += 35.0f * deltaTime;
    if (glfwGetKey(window, GLFW_KEY_RIGHT) == GLFW_PRESS || glfwGetKey(window, GLFW_KEY_UP) == GLFW_PRESS)
        sunAngle -= 35.0f * deltaTime;
    if (sunAngle >= 360.0f)
        sunAngle -= 360.0f;
    if (sunAngle < 0.0f)
        sunAngle += 360.0f;

    if (glfwGetKey(window, GLFW_KEY_1) == GLFW_PRESS) cameraMode = CameraMode::Free;
    if (glfwGetKey(window, GLFW_KEY_2) == GLFW_PRESS) cameraMode = CameraMode::Top;
    if (glfwGetKey(window, GLFW_KEY_3) == GLFW_PRESS) cameraMode = CameraMode::Follow;

    if (glfwGetKey(window, GLFW_KEY_SPACE) == GLFW_PRESS && !keySpacePressed)
    {
        paused = !paused;
        keySpacePressed = true;
    }
    if (glfwGetKey(window, GLFW_KEY_SPACE) == GLFW_RELEASE) keySpacePressed = false;

    if (glfwGetKey(window, GLFW_KEY_R) == GLFW_PRESS && !keyRPressed)
    {
        for (int i = 0; i < static_cast<int>(vehicles.size()); ++i)
            vehicles[i].reset(static_cast<float>(i % 3) * 7.0f);
        keyRPressed = true;
    }
    if (glfwGetKey(window, GLFW_KEY_R) == GLFW_RELEASE) keyRPressed = false;

    if (glfwGetKey(window, GLFW_KEY_N) == GLFW_PRESS && !keyNPressed)
    {
        nightMode = !nightMode;
        keyNPressed = true;
    }
    if (glfwGetKey(window, GLFW_KEY_N) == GLFW_RELEASE) keyNPressed = false;
}

glm::mat4 calculateViewMatrix(const std::vector<Vehicle>& vehicles)
{
    if (cameraMode == CameraMode::Top)
        return glm::lookAt(glm::vec3(0.0f, 62.0f, 0.1f), glm::vec3(0.0f), glm::vec3(0.0f, 0.0f, -1.0f));

    if (cameraMode == CameraMode::Follow && !vehicles.empty())
    {
        const Vehicle& target = vehicles[0];
        glm::vec3 forward = target.forward();
        glm::vec3 eye = target.position - forward * 6.5f + glm::vec3(0.0f, 3.2f, 0.0f);
        glm::vec3 center = target.position + forward * 2.0f + glm::vec3(0.0f, 0.8f, 0.0f);
        return glm::lookAt(eye, center, glm::vec3(0.0f, 1.0f, 0.0f));
    }

    return camera.GetViewMatrix();
}

void mouse_callback(GLFWwindow* window, double xposIn, double yposIn)
{
    if (cameraMode != CameraMode::Free)
        return;

    float xpos = static_cast<float>(xposIn);
    float ypos = static_cast<float>(yposIn);
    if (firstMouse)
    {
        lastX = xpos;
        lastY = ypos;
        firstMouse = false;
    }

    float xoffset = xpos - lastX;
    float yoffset = lastY - ypos;
    lastX = xpos;
    lastY = ypos;
    camera.ProcessMouseMovement(xoffset, yoffset);
}

void scroll_callback(GLFWwindow* window, double xoffset, double yoffset)
{
    camera.ProcessMouseScroll(static_cast<float>(yoffset));
}

void framebuffer_size_callback(GLFWwindow* window, int width, int height)
{
    glViewport(0, 0, width, height);
}

void drawCube(Shader& shader, unsigned int cubeVAO, const glm::vec3& position, const glm::vec3& scale,
              const glm::vec3& color, float rotationY, bool lighting, float alpha)
{
    glm::mat4 model(1.0f);
    model = glm::translate(model, position);
    model = glm::rotate(model, rotationY, glm::vec3(0.0f, 1.0f, 0.0f));
    model = glm::scale(model, scale);

    shader.setMat4("model", model);
    shader.setVec3("objectColor", color);
    shader.setBool("useLighting", lighting);
    shader.setFloat("alpha", alpha);

    glBindVertexArray(cubeVAO);
    glDrawArrays(GL_TRIANGLES, 0, 36);
}

unsigned int createCubeVAO()
{
    float vertices[] = {
        -0.5f,-0.5f,-0.5f, 0.0f, 0.0f,-1.0f,  0.5f,-0.5f,-0.5f, 0.0f, 0.0f,-1.0f,  0.5f, 0.5f,-0.5f, 0.0f, 0.0f,-1.0f,
         0.5f, 0.5f,-0.5f, 0.0f, 0.0f,-1.0f, -0.5f, 0.5f,-0.5f, 0.0f, 0.0f,-1.0f, -0.5f,-0.5f,-0.5f, 0.0f, 0.0f,-1.0f,
        -0.5f,-0.5f, 0.5f, 0.0f, 0.0f, 1.0f,  0.5f,-0.5f, 0.5f, 0.0f, 0.0f, 1.0f,  0.5f, 0.5f, 0.5f, 0.0f, 0.0f, 1.0f,
         0.5f, 0.5f, 0.5f, 0.0f, 0.0f, 1.0f, -0.5f, 0.5f, 0.5f, 0.0f, 0.0f, 1.0f, -0.5f,-0.5f, 0.5f, 0.0f, 0.0f, 1.0f,
        -0.5f, 0.5f, 0.5f,-1.0f, 0.0f, 0.0f, -0.5f, 0.5f,-0.5f,-1.0f, 0.0f, 0.0f, -0.5f,-0.5f,-0.5f,-1.0f, 0.0f, 0.0f,
        -0.5f,-0.5f,-0.5f,-1.0f, 0.0f, 0.0f, -0.5f,-0.5f, 0.5f,-1.0f, 0.0f, 0.0f, -0.5f, 0.5f, 0.5f,-1.0f, 0.0f, 0.0f,
         0.5f, 0.5f, 0.5f, 1.0f, 0.0f, 0.0f,  0.5f, 0.5f,-0.5f, 1.0f, 0.0f, 0.0f,  0.5f,-0.5f,-0.5f, 1.0f, 0.0f, 0.0f,
         0.5f,-0.5f,-0.5f, 1.0f, 0.0f, 0.0f,  0.5f,-0.5f, 0.5f, 1.0f, 0.0f, 0.0f,  0.5f, 0.5f, 0.5f, 1.0f, 0.0f, 0.0f,
        -0.5f,-0.5f,-0.5f, 0.0f,-1.0f, 0.0f,  0.5f,-0.5f,-0.5f, 0.0f,-1.0f, 0.0f,  0.5f,-0.5f, 0.5f, 0.0f,-1.0f, 0.0f,
         0.5f,-0.5f, 0.5f, 0.0f,-1.0f, 0.0f, -0.5f,-0.5f, 0.5f, 0.0f,-1.0f, 0.0f, -0.5f,-0.5f,-0.5f, 0.0f,-1.0f, 0.0f,
        -0.5f, 0.5f,-0.5f, 0.0f, 1.0f, 0.0f,  0.5f, 0.5f,-0.5f, 0.0f, 1.0f, 0.0f,  0.5f, 0.5f, 0.5f, 0.0f, 1.0f, 0.0f,
         0.5f, 0.5f, 0.5f, 0.0f, 1.0f, 0.0f, -0.5f, 0.5f, 0.5f, 0.0f, 1.0f, 0.0f, -0.5f, 0.5f,-0.5f, 0.0f, 1.0f, 0.0f
    };

    unsigned int VBO, VAO;
    glGenVertexArrays(1, &VAO);
    glGenBuffers(1, &VBO);
    glBindBuffer(GL_ARRAY_BUFFER, VBO);
    glBufferData(GL_ARRAY_BUFFER, sizeof(vertices), vertices, GL_STATIC_DRAW);
    glBindVertexArray(VAO);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), (void*)0);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), (void*)(3 * sizeof(float)));
    glEnableVertexAttribArray(1);
    return VAO;
}
