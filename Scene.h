#pragma once
#include "Config.h"
#include "Primitives.h"

class PhysicsWorld;

class Scene
{
public:
    std::vector<CircleData> circles;
    std::vector<PolygonVk> polygons;
    std::vector<Vertex> polygonVertices;
    std::vector<Curve> lines;

    void UpdatePolygonVertices(const PhysicsWorld& physicsWorld);
    size_t AddCurve(const std::vector<glm::vec2>& points, glm::vec4 color, float thickness);
    void addRandomCircle(PhysicsWorld& physics);
    void addPhysicalPolygon(PhysicsWorld& physics, glm::vec2 pos, const std::vector<glm::vec2>& localVerts, glm::vec4 color, float density);
    void addRandomPolygon(PhysicsWorld& physics);
    void addPhysicalCircle(PhysicsWorld& physics, glm::vec2 pos, float radius, glm::vec4 color, float mass);
    void addStaticQuad(PhysicsWorld& physics, glm::vec2 center, glm::vec2 halfExtents, glm::vec4 color);
    void addStaticChain(PhysicsWorld& physics, const std::vector<glm::vec2>& points,
        glm::vec4 color, float thickness);

    void addRandomChain(PhysicsWorld& physics);
    void changeIndex(uint32_t initialIndex, uint32_t newIndex);

    void updateSceneIndices(const std::vector<uint32_t>& oldToNew);

    // Тестовая функция для генерации графика функции (синусоиды)
    void AddSineWave(float startX, float endX, float step, float amplitude, float offsetY, glm::vec4 color, float thickness);
    
};