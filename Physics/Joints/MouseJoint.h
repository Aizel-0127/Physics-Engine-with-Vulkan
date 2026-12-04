/*
* Copyright (c) 2006-2007 Erin Catto http://www.box2d.org
*
* THIS IS ALTERED VERSION OF ORIGINAL LIBRARY Box2D
*/

#ifndef PHYS_MOUSE_JOINT_H
#define PHYS_MOUSE_JOINT_H

#include "Joint.h"

namespace phys
{

    /// Mouse joint definition. Требует мировую целевую точку и настройки пружины.
    /// Перед созданием сустава обязательно вызови Initialize(...) —
    /// он кэширует локальный анкер в bodyB.
    struct MouseJointDef : public JointDef
    {
        MouseJointDef()
        {
            type = e_mouseJoint;
            target.Set(0.0f, 0.0f);
            localAnchorB.Set(0.0f, 0.0f);
            maxForce = 0.0f;
            frequencyHz = 5.0f;
            dampingRatio = 0.7f;
        }

        /// Инициализация сустава для заданного тела и мировой точки.
        /// bodyA намеренно указывает на то же тело — MouseJoint его не использует,
        /// но так безопаснее с точки зрения индексации.
        void Initialize(std::vector<Rigidbody2D>& bodies, uint32 bodyIndex, const Vec2& targetPoint)
        {
            bodyA = bodyIndex;
            bodyB = bodyIndex;
            target = targetPoint;
            localAnchorB = bodies[bodyB].GetLocalPoint(targetPoint);
        }

        /// Мировая точка, к которой стремится анкер сустава.
        Vec2 target;

        /// Локальный анкер в bodyB (заполняется в Initialize).
        Vec2 localAnchorB;

        /// Максимальная сила, с которой сустав может тянуть тело.
        float32 maxForce;

        /// Частота пружины (Гц).
        float32 frequencyHz;

        /// Коэффициент демпфирования (0 = нет, 1 = критическое).
        float32 dampingRatio;
    };

    class MouseJoint : public Joint
    {
    public:
        Vec2 GetAnchorA(std::vector<Rigidbody2D>& bodies) const;
        Vec2 GetAnchorB(std::vector<Rigidbody2D>& bodies) const;
        Vec2 GetReactionForce(float32 inv_dt) const;
        float32 GetReactionTorque(float32 inv_dt) const;

        /// Установить целевую мировую точку.
        void SetTarget(const Vec2& target);
        const Vec2& GetTarget() const { return m_targetA; }

        void SetMaxForce(float32 force) { m_maxForce = force; }
        float32 GetMaxForce() const { return m_maxForce; }

        void SetFrequency(float32 hz) { m_frequencyHz = hz; }
        float32 GetFrequency() const { return m_frequencyHz; }

        void SetDampingRatio(float32 ratio) { m_dampingRatio = ratio; }
        float32 GetDampingRatio() const { return m_dampingRatio; }

        /// Сдвинуть мировую целевую точку (тела не трогаем).
        void ShiftOrigin(const Vec2& newOrigin) { m_targetA -= newOrigin; }

    protected:
        friend class Joint;

        MouseJoint(const MouseJointDef* def);

        virtual void InitVelocityConstraints(std::vector<Rigidbody2D>& bodies,
            float dt, float dtRatio, bool warmStarting) override;
        virtual void SolveVelocityConstraints(std::vector<Rigidbody2D>& bodies) override;
        virtual bool SolvePositionConstraints(std::vector<Rigidbody2D>& bodies) override;

        // Solver shared
        Vec2 m_localAnchorB;
        Vec2 m_targetA;
        float32 m_frequencyHz;
        float32 m_dampingRatio;
        float32 m_beta;

        Vec2 m_impulse;
        float32 m_maxForce;
        float32 m_gamma;

        // Solver temp
        float32 dt_curr;        // сохраняется из InitVelocityConstraints, нужен в SolveVelocityConstraints
        Vec2 m_rB;
        float32 m_invMassB;
        float32 m_invIB;
        Mat22 m_mass;
        Vec2 m_C;
    };

} // namespace phys

#endif // PHYS_MOUSE_JOINT_H