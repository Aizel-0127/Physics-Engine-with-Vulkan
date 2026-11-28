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

// Структура для хранения контакта (аналог b2Contact)
struct ContactConstraint {
    Rigidbody2D* bodyA{};
    Rigidbody2D* bodyB{};
    phys::Manifold manifold{};
    phys::Vec2 normal = { 0.0f,0.0f };         // Нормаль в мировых координатах
    int childA = 0;
    int childB = 0;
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

    // Управление телами
    size_t addBody(const Rigidbody2D& body);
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
    
    ~PhysicsWorld();

private:
    bool areConnectedByJoint(size_t bodyAIndex, size_t bodyBIndex) const;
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
    std::vector<phys::Joint*> joints;
    float accumulator = 0.0f;

    static constexpr float FIXED_TIMESTEP = 1.0f / 120.0f; // 120 Гц
    static constexpr float MAX_FRAME_TIME = 0.25f;          // Защита от spiral of death
};