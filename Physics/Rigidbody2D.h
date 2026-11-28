#pragma once
#include "PhysicsMath.h"
#include "Shape.h"

enum class BodyType {
    Static,     // Неподвижное (стены, земля). invMass = 0
    Kinematic,  // Движется по скрипту, силы игнорируются (для будущих платформ)
    Dynamic     // Полноценная физика
};

struct Rigidbody2D {
    phys::Transform transform; // Заменяет position и angle
    phys::Vec2 localCenter{ 0.0f, 0.0f };
    phys::Vec2 velocity{ 0.0f, 0.0f };
    float angularVelocity = 0.0f;

    phys::Vec2 forceAccumulator = phys::Vec2(0.0f, 0.0f);
    float torque = 0.0f;             // Накопленный момент сил
    float angularDamping = 0.0f;     // Коэффициент затухания вращения (0 = нет затухания)

    float mass = 1.0f;
    float invMass = 1.0f;
    float inertia = 1.0f;
    float invInertia = 1.0f;

    float restitution = 0.5f;
    float friction = 0.3f;

    bool isSleeping = false;
    float sleepTimer = 0.0f; // Сколько времени объект почти неподвижен
    BodyType type = BodyType::Dynamic;
    phys::Shape* shape = nullptr; // Указатель на геометрию


    // Удобные сеттеры
    void setMass(float m) {
        mass = m;
        invMass = (m > 0.0f) ? (1.0f / m) : 0.0f;
    }
    void makeStatic() {
        type = BodyType::Static;
        setMass(0.0f);
        velocity = phys::Vec2(0.0f, 0.0f);
    }
    // Преобразовать точку из мира в локальные координаты тела
    phys::Vec2 GetLocalPoint(const phys::Vec2& worldPoint) const {
        // Перевод в локальные координаты относительно Origin (добавляем localCenter)
        return phys::MulT(transform.q, worldPoint - transform.p) + localCenter;
    }

    phys::Vec2 GetWorldPoint(const phys::Vec2& localPoint) const {
        // Перевод в мир из локальных координат Origin
        return transform.p + phys::Mul(transform.q, localPoint - localCenter);
    }

    // Получить скорость конкретной точки в мире (нужно для импульсов)
    phys::Vec2 GetLinearVelocityFromWorldPoint(const phys::Vec2& worldPoint) const {
        return velocity + phys::Cross(angularVelocity, worldPoint - transform.p);
    }
    float GetAngle() const { return transform.q.GetAngle(); }
};