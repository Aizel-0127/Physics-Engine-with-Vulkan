#pragma once
#include "Config.h"
#include "Physics/Rigidbody2D.h"
#include "Physics/PhysicsMath.h"
#include "Physics/PhysicsSettings.h"
#include "Physics/Shape.h"
#include "Physics/Joints/Joint.h"

const int MAX_ITER_VELOCITY_SOLVER = 8;
const int MAX_ITER_POSITION_SOLVER = 3;

struct GravitySettings {
    // 1. Нисходящая (однородная) гравитация
    bool enableDownward = true;
    phys::Vec2 downwardDirection = { 0.0f, 1.0f }; // Y вниз (как в экранных координатах)
    float downwardStrength = 9.80f;            // пикселей в секунду^2

    // 2. Взаимная (ньютоновская) гравитация между телами
    bool enableMutual = false;
    float gravitationalConstant = 1000.0f;       // Подбирается для геймплея (не реальное G)

    float mutualSoftening = 50.0f; // Радиус смягчения в пикселях
};

struct WorldBounds {
    float x_min = 0.0f, y_min = 0.0f;
    float x_max = 0.0f, y_max = 0.0f;

    float Width()  const { return x_max - x_min; }
    float Height() const { return y_max - y_min; }
    phys::Vec2 Center() const { return { (x_min + x_max) * 0.5f, (y_min + y_max) * 0.5f }; }
};

// Структура для хранения контакта (аналог b2Contact)
struct ContactConstraint {
    Rigidbody2D* bodyA{};
    Rigidbody2D* bodyB{};
    phys::Manifold manifold{};
    phys::Vec2 normal = { 0.0f,0.0f };         // Нормаль в мировых координатах
    int shapeIndexA = 0; // Индекс формы в векторе bodyA->shapes
    int shapeIndexB = 0; // Индекс формы в векторе bodyB->shapes
    int childA = 0;     // Индекс сегмента (для цепочек)
    int childB = 0;     // Индекс сегмента (для цепочек)
    float friction = 0.0f;
    float restitution = 0.0f;

    // Данные для точек контакта (для Warm Starting)
    struct PointConstraint {
        phys::Vec2 rA = { 0.0f,0.0f };
        phys::Vec2 rB = { 0.0f,0.0f };
        float separation = 0.0f;
        float normalImpulse = 0.0f;
        float tangentImpulse = 0.0f;
        float normalMass = 0.0f;
        float tangentMass = 0.0f;
        float velocityBias = 0.0f;
    } points[2];
};

class PhysicsWorld {

public:
    GravitySettings gravitySettings;
    WorldBounds worldBounds;


    // Управление телами
    size_t addBody(Rigidbody2D body);
    Rigidbody2D& getBody(size_t index) { return bodies[index]; }
    const std::vector<Rigidbody2D>& getBodies() const { return bodies; }
    std::vector<Rigidbody2D>& getBodiesNotConst() { return bodies; }
    size_t getBodyCount() const { return bodies.size(); }
    void clearBodies();
    size_t addStaticBox(glm::vec2 center, glm::vec2 halfExtents);
    // Симуляция
    void update(float realDeltaTime, float timeScale); // Вызывается каждый кадр
    phys::Joint* addJoint(const phys::JointDef* def);
    void deleteJoint(size_t index);
    float getTotalEnergy() const;
    std::vector<uint32_t> removeBodies(const std::vector<size_t>& indicesToRemove);
    void clearPersistentContacts();

    ~PhysicsWorld();

private:
    bool areConnectedByJoint(size_t bodyAIndex, size_t bodyBIndex) const;
    void clampVelocities();
    void validateJoints();
    void findCollisions(std::vector<ContactConstraint>& contacts);
    
    void matchAndTransferImpulses(std::vector<ContactConstraint>& newContacts);
    void step(float fixedDt);          // Один шаг физики
    void applyGravity();               // Применение гравитации к силам
    void integrate(float dt);          // Полу-неявный Эйлер

    void prepareContact(ContactConstraint& cc);

    void warmStartContact(ContactConstraint& cc);

    void solveContactVelocity(ContactConstraint& cc);

    bool solveContactPosition(ContactConstraint& cc);

    std::vector<ContactConstraint> m_persistentContacts;
    std::vector<Rigidbody2D> bodies;
    std::vector <std::unique_ptr<phys::Joint>> joints;
    float accumulator = 0.0f;

    static constexpr float FIXED_TIMESTEP = 1.0f / 120.0f; // 120 Гц
    static constexpr float MAX_FRAME_TIME = 0.25f;          // Защита от spiral of death
};