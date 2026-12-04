#pragma once
#include "PhysicsMath.h"
#include "Shape.h"
#include <memory>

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
    std::vector<std::unique_ptr<phys::Shape>> shapes;
    //phys::Shape* shape = nullptr; // Указатель на геометрию

     // Конструктор по умолчанию
    Rigidbody2D() = default;

    // Запрещаем копирование (так как внутри unique_ptr)
    Rigidbody2D(const Rigidbody2D&) = delete;
    Rigidbody2D& operator=(const Rigidbody2D&) = delete;

    // Разрешаем перемещение (это нужно для работы std::vector)
    Rigidbody2D(Rigidbody2D&&) noexcept = default;
    Rigidbody2D& operator=(Rigidbody2D&&) noexcept = default;

    // Удобные сеттеры
    void setMass(float m) {
        mass = m;
        invMass = (m > 0.0f) ? (1.0f / m) : 0.0f;
    }
    void setInertia(float inrt) {
        inertia = inrt;
        invInertia = (inrt > 0.0f) ? (1.0f / inrt) : 0.0f;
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

    void ComputeMass(float density)
    {
        phys::MassData totalMassData;
        totalMassData.mass = 0.0f;
        totalMassData.center.SetZero();
        totalMassData.I = 0.0f;

        for (int i = 0; i < shapes.size(); i++) {
            phys::MassData shapeMassData;
            // Плотность можно вынести в параметры тела, сейчас ставим 1.0
            shapes[i]->ComputeMass(&shapeMassData, density);

            // Смещаем центр масс формы относительно начала координат тела
            phys::Vec2 oldCenter = totalMassData.center;
            totalMassData.mass += shapeMassData.mass;

            if (totalMassData.mass > 0.0f) {
                // Формула центра масс для составного тела
                totalMassData.center = (oldCenter * (totalMassData.mass - shapeMassData.mass) +
                    shapeMassData.center * shapeMassData.mass) * (1 / totalMassData.mass);
            }

            // Теорема Штейнера (перенос момента инерции)
            phys::Vec2 d = shapeMassData.center - totalMassData.center;
            totalMassData.I += shapeMassData.I + shapeMassData.mass * phys::Dot(d, d);
        }

        // Обновляем тело
        this->mass = totalMassData.mass;
        this->inertia = totalMassData.I;
        this->localCenter = totalMassData.center; // ВАЖНО: локальный центр масс сместился!

        if (mass > 0.0f) {
            this->invMass = 1.0f / mass;
            this->invInertia = (inertia > 0.0f) ? 1.0f / inertia : 0.0f;
        }
        else {
            this->invMass = 0.0f;
            this->invInertia = 0.0f;
        }
    };
};