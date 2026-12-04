/*
* Copyright (c) 2006-2011 Erin Catto http://www.box2d.org
*
* This software is provided 'as-is', without any express or implied
* warranty.  In no event will the authors be held liable for any damages
* arising from the use of this software.
* Permission is granted to anyone to use this software for any purpose,
* including commercial applications, and to alter it and redistribute it
* freely, subject to the following restrictions:
* 1. The origin of this software must not be misrepresented; you must not
* claim that you wrote the original software. If you use this software
* in a product, an acknowledgment in the product documentation would be
* appreciated but is not required.
* 2. Altered source versions must be plainly marked as such, and must not be
* misrepresented as being the original software.
* 3. This notice may not be removed or altered from any source distribution.
* 
* THIS IS ALTERED VERSION OF ORIGINAL LIBRARY Box2D
*/

#include "FrictionJoint.h"

namespace phys
{

// Point-to-point constraint
// Cdot = v2 - v1
//      = v2 + cross(w2, r2) - v1 - cross(w1, r1)
// J = [-I -r1_skew I r2_skew ]
// Identity used:
// w k % (rx i + ry j) = w * (-ry i + rx j)

// Angle constraint
// Cdot = w2 - w1
// J = [0 0 -1 0 0 1]
// K = invI1 + invI2

void FrictionJointDef::Initialize(std::vector<Rigidbody2D>& bodies, uint32 bA, uint32 bB, const Vec2& anchor)
{
	bodyA = bA;
	bodyB = bB;
	localAnchorA = bodies[bodyA].GetLocalPoint(anchor);
	localAnchorB = bodies[bodyB].GetLocalPoint(anchor);
}

FrictionJoint::FrictionJoint(const FrictionJointDef* def)
: Joint(def)
{
	m_localAnchorA = def->localAnchorA;
	m_localAnchorB = def->localAnchorB;

	m_linearImpulse.SetZero();
	m_angularImpulse = 0.0f;

	m_maxForce = def->maxForce;
	m_maxTorque = def->maxTorque;
}

void FrictionJoint::InitVelocityConstraints(std::vector<Rigidbody2D>& bodies, float dt, float dtRatio, bool warmStarting)
{
	m_dt = dt;
	m_localCenterA = bodies[m_bodyA].localCenter;
	m_localCenterB = bodies[m_bodyB].localCenter;
	m_invMassA = bodies[m_bodyA].invMass;
	m_invMassB = bodies[m_bodyB].invMass;
	m_invIA = bodies[m_bodyA].invInertia;
	m_invIB = bodies[m_bodyB].invInertia;

	float32 aA = bodies[m_bodyA].transform.q.GetAngle();
	phys::Vec2 vA = bodies[m_bodyA].velocity;
	float32 wA = bodies[m_bodyA].angularVelocity;

	float32 aB = bodies[m_bodyB].transform.q.GetAngle();
	phys::Vec2 vB = bodies[m_bodyB].velocity;
	float32 wB = bodies[m_bodyB].angularVelocity;

	Rot qA(aA), qB(aB);

	// Compute the effective mass matrix.
	m_rA = Mul(qA, m_localAnchorA - m_localCenterA);
	m_rB = Mul(qB, m_localAnchorB - m_localCenterB);

	// J = [-I -r1_skew I r2_skew]
	//     [ 0       -1 0       1]
	// r_skew = [-ry; rx]

	// Matlab
	// K = [ mA+r1y^2*iA+mB+r2y^2*iB,  -r1y*iA*r1x-r2y*iB*r2x,          -r1y*iA-r2y*iB]
	//     [  -r1y*iA*r1x-r2y*iB*r2x, mA+r1x^2*iA+mB+r2x^2*iB,           r1x*iA+r2x*iB]
	//     [          -r1y*iA-r2y*iB,           r1x*iA+r2x*iB,                   iA+iB]

	float32 mA = m_invMassA, mB = m_invMassB;
	float32 iA = m_invIA, iB = m_invIB;

	Mat22 K;
	K.ex.x = mA + mB + iA * m_rA.y * m_rA.y + iB * m_rB.y * m_rB.y;
	K.ex.y = -iA * m_rA.x * m_rA.y - iB * m_rB.x * m_rB.y;
	K.ey.x = K.ex.y;
	K.ey.y = mA + mB + iA * m_rA.x * m_rA.x + iB * m_rB.x * m_rB.x;

	m_linearMass = K.GetInverse();

	m_angularMass = iA + iB;
	if (m_angularMass > 0.0f)
	{
		m_angularMass = 1.0f / m_angularMass;
	}

	if (warmStarting)
	{
		// Scale impulses to support a variable time step.
		m_linearImpulse *= dtRatio;
		m_angularImpulse *= dtRatio;

		Vec2 P(m_linearImpulse.x, m_linearImpulse.y);
		vA -= mA * P;
		wA -= iA * (Cross(m_rA, P) + m_angularImpulse);
		vB += mB * P;
		wB += iB * (Cross(m_rB, P) + m_angularImpulse);
	}
	else
	{
		m_linearImpulse.SetZero();
		m_angularImpulse = 0.0f;
	}

	bodies[m_bodyA].velocity = vA;
	bodies[m_bodyA].angularVelocity = wA;
	bodies[m_bodyB].velocity = vB;
	bodies[m_bodyB].angularVelocity = wB;
}

void FrictionJoint::SolveVelocityConstraints(std::vector<Rigidbody2D>& bodies)
{
	phys::Vec2 vA = bodies[m_bodyA].velocity;
	float32 wA = bodies[m_bodyA].angularVelocity;
	phys::Vec2 vB = bodies[m_bodyB].velocity;
	float32 wB = bodies[m_bodyB].angularVelocity;

	float32 mA = m_invMassA, mB = m_invMassB;
	float32 iA = m_invIA, iB = m_invIB;

	float32 h = m_dt;

	// Solve angular friction
	{
		float32 Cdot = wB - wA;
		float32 impulse = -m_angularMass * Cdot;

		float32 oldImpulse = m_angularImpulse;
		float32 maxImpulse = h * m_maxTorque;
		m_angularImpulse = Clamp(m_angularImpulse + impulse, -maxImpulse, maxImpulse);
		impulse = m_angularImpulse - oldImpulse;

		wA -= iA * impulse;
		wB += iB * impulse;
	}

	// Solve linear friction
	{
		Vec2 Cdot = vB + Cross(wB, m_rB) - vA - Cross(wA, m_rA);

		Vec2 impulse = -Mul(m_linearMass, Cdot);
		Vec2 oldImpulse = m_linearImpulse;
		m_linearImpulse += impulse;

		float32 maxImpulse = h * m_maxForce;

		if (m_linearImpulse.LengthSquared() > maxImpulse * maxImpulse)
		{
			m_linearImpulse.Normalize();
			m_linearImpulse *= maxImpulse;
		}

		impulse = m_linearImpulse - oldImpulse;

		vA -= mA * impulse;
		wA -= iA * Cross(m_rA, impulse);

		vB += mB * impulse;
		wB += iB * Cross(m_rB, impulse);
	}

	bodies[m_bodyA].velocity = vA;
	bodies[m_bodyA].angularVelocity = wA;
	bodies[m_bodyB].velocity = vB;
	bodies[m_bodyB].angularVelocity = wB;
}

bool FrictionJoint::SolvePositionConstraints(std::vector<Rigidbody2D>& bodies)
{
	PHYS_NOT_USED(bodies);

	return true;
}

Vec2 FrictionJoint::GetAnchorA(std::vector<Rigidbody2D>& bodies) const
{
	return bodies[m_bodyA].GetWorldPoint(m_localAnchorA);
}

Vec2 FrictionJoint::GetAnchorB(std::vector<Rigidbody2D>& bodies) const
{
	return  bodies[m_bodyB].GetWorldPoint(m_localAnchorB);
}

Vec2 FrictionJoint::GetReactionForce(float32 inv_dt) const
{
	return inv_dt * m_linearImpulse;
}

float32 FrictionJoint::GetReactionTorque(float32 inv_dt) const
{
	return inv_dt * m_angularImpulse;
}

void FrictionJoint::SetMaxForce(float32 force)
{
	assert(IsValid(force) && force >= 0.0f);
	m_maxForce = force;
}

float32 FrictionJoint::GetMaxForce() const
{
	return m_maxForce;
}

void FrictionJoint::SetMaxTorque(float32 torque)
{
	assert(IsValid(torque) && torque >= 0.0f);
	m_maxTorque = torque;
}

float32 FrictionJoint::GetMaxTorque() const
{
	return m_maxTorque;
}

} // namespace phys
