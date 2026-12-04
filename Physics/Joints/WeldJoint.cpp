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

#include "WeldJoint.h"

namespace phys
{

// Point-to-point constraint
// C = p2 - p1
// Cdot = v2 - v1
//      = v2 + cross(w2, r2) - v1 - cross(w1, r1)
// J = [-I -r1_skew I r2_skew ]
// Identity used:
// w k % (rx i + ry j) = w * (-ry i + rx j)

// Angle constraint
// C = angle2 - angle1 - referenceAngle
// Cdot = w2 - w1
// J = [0 0 -1 0 0 1]
// K = invI1 + invI2

void WeldJointDef::Initialize(std::vector<Rigidbody2D>& bodies, uint32 bA, uint32 bB, const Vec2& anchor)
{
	bodyA = bA;
	bodyB = bB;
	localAnchorA = bodies[bodyA].GetLocalPoint(anchor);
	localAnchorB = bodies[bodyB].GetLocalPoint(anchor);
	referenceAngle = bodies[bodyB].GetAngle() - bodies[bodyA].GetAngle();
}

WeldJoint::WeldJoint(const WeldJointDef* def)
: Joint(def)
{
	m_localAnchorA = def->localAnchorA;
	m_localAnchorB = def->localAnchorB;
	m_referenceAngle = def->referenceAngle;
	m_frequencyHz = def->frequencyHz;
	m_dampingRatio = def->dampingRatio;

	m_impulse.SetZero();
}

void WeldJoint::InitVelocityConstraints(std::vector<Rigidbody2D>& bodies, float dt, float dtRatio, bool warmStarting)
{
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

	Mat33 K;
	K.ex.x = mA + mB + m_rA.y * m_rA.y * iA + m_rB.y * m_rB.y * iB;
	K.ey.x = -m_rA.y * m_rA.x * iA - m_rB.y * m_rB.x * iB;
	K.ez.x = -m_rA.y * iA - m_rB.y * iB;
	K.ex.y = K.ey.x;
	K.ey.y = mA + mB + m_rA.x * m_rA.x * iA + m_rB.x * m_rB.x * iB;
	K.ez.y = m_rA.x * iA + m_rB.x * iB;
	K.ex.z = K.ez.x;
	K.ey.z = K.ez.y;
	K.ez.z = iA + iB;

	if (m_frequencyHz > 0.0f)
	{
		K.GetInverse22(&m_mass);

		float32 invM = iA + iB;
		float32 m = invM > 0.0f ? 1.0f / invM : 0.0f;

		float32 C = aB - aA - m_referenceAngle;

		// Frequency
		float32 omega = 2.0f * pi * m_frequencyHz;

		// Damping coefficient
		float32 d = 2.0f * m * m_dampingRatio * omega;

		// Spring stiffness
		float32 k = m * omega * omega;

		// magic formulas
		float32 h = dt;
		m_gamma = h * (d + h * k);
		m_gamma = m_gamma != 0.0f ? 1.0f / m_gamma : 0.0f;
		m_bias = C * h * k * m_gamma;

		invM += m_gamma;
		m_mass.ez.z = invM != 0.0f ? 1.0f / invM : 0.0f;
	}
	else if (K.ez.z == 0.0f)
	{
		K.GetInverse22(&m_mass);
		m_gamma = 0.0f;
		m_bias = 0.0f;
	}
	else
	{
		K.GetSymInverse33(&m_mass);
		m_gamma = 0.0f;
		m_bias = 0.0f;
	}

	if (warmStarting)
	{
		// Scale impulses to support a variable time step.
		m_impulse *= dtRatio;

		Vec2 P(m_impulse.x, m_impulse.y);

		vA -= mA * P;
		wA -= iA * (Cross(m_rA, P) + m_impulse.z);

		vB += mB * P;
		wB += iB * (Cross(m_rB, P) + m_impulse.z);
	}
	else
	{
		m_impulse.SetZero();
	}

	bodies[m_bodyA].velocity = vA;
	bodies[m_bodyA].angularVelocity = wA;
	bodies[m_bodyB].velocity = vB;
	bodies[m_bodyB].angularVelocity = wB;
}

void WeldJoint::SolveVelocityConstraints(std::vector<Rigidbody2D>& bodies)
{
	phys::Vec2 vA = bodies[m_bodyA].velocity;
	float32 wA = bodies[m_bodyA].angularVelocity;
	phys::Vec2 vB = bodies[m_bodyB].velocity;
	float32 wB = bodies[m_bodyB].angularVelocity;


	float32 mA = m_invMassA, mB = m_invMassB;
	float32 iA = m_invIA, iB = m_invIB;

	if (m_frequencyHz > 0.0f)
	{
		float32 Cdot2 = wB - wA;

		float32 impulse2 = -m_mass.ez.z * (Cdot2 + m_bias + m_gamma * m_impulse.z);
		m_impulse.z += impulse2;

		wA -= iA * impulse2;
		wB += iB * impulse2;

		Vec2 Cdot1 = vB + Cross(wB, m_rB) - vA - Cross(wA, m_rA);

		Vec2 impulse1 = -Mul22(m_mass, Cdot1);
		m_impulse.x += impulse1.x;
		m_impulse.y += impulse1.y;

		Vec2 P = impulse1;

		vA -= mA * P;
		wA -= iA * Cross(m_rA, P);

		vB += mB * P;
		wB += iB * Cross(m_rB, P);
	}
	else
	{
		Vec2 Cdot1 = vB + Cross(wB, m_rB) - vA - Cross(wA, m_rA);
		float32 Cdot2 = wB - wA;
		Vec3 Cdot(Cdot1.x, Cdot1.y, Cdot2);

		Vec3 impulse = -Mul(m_mass, Cdot);
		m_impulse += impulse;

		Vec2 P(impulse.x, impulse.y);

		vA -= mA * P;
		wA -= iA * (Cross(m_rA, P) + impulse.z);

		vB += mB * P;
		wB += iB * (Cross(m_rB, P) + impulse.z);
	}

	bodies[m_bodyA].velocity = vA;
	bodies[m_bodyA].angularVelocity = wA;

	bodies[m_bodyB].velocity = vB;
	bodies[m_bodyB].angularVelocity = wB;
}

bool WeldJoint::SolvePositionConstraints(std::vector<Rigidbody2D>& bodies)
{
	phys::Vec2 cA = bodies[m_bodyA].transform.p;
	float32 aA = bodies[m_bodyA].GetAngle();
	phys::Vec2 cB = bodies[m_bodyB].transform.p;
	float32 aB = bodies[m_bodyB].GetAngle();

	Rot qA(aA), qB(aB);

	float32 mA = m_invMassA, mB = m_invMassB;
	float32 iA = m_invIA, iB = m_invIB;

	Vec2 rA = Mul(qA, m_localAnchorA - m_localCenterA);
	Vec2 rB = Mul(qB, m_localAnchorB - m_localCenterB);

	float32 positionError, angularError;

	Mat33 K;
	K.ex.x = mA + mB + rA.y * rA.y * iA + rB.y * rB.y * iB;
	K.ey.x = -rA.y * rA.x * iA - rB.y * rB.x * iB;
	K.ez.x = -rA.y * iA - rB.y * iB;
	K.ex.y = K.ey.x;
	K.ey.y = mA + mB + rA.x * rA.x * iA + rB.x * rB.x * iB;
	K.ez.y = rA.x * iA + rB.x * iB;
	K.ex.z = K.ez.x;
	K.ey.z = K.ez.y;
	K.ez.z = iA + iB;

	if (m_frequencyHz > 0.0f)
	{
		Vec2 C1 =  cB + rB - cA - rA;

		positionError = C1.Length();
		angularError = 0.0f;

		Vec2 P = -K.Solve22(C1);

		cA -= mA * P;
		aA -= iA * Cross(rA, P);

		cB += mB * P;
		aB += iB * Cross(rB, P);
	}
	else
	{
		Vec2 C1 =  cB + rB - cA - rA;
		float32 C2 = aB - aA - m_referenceAngle;

		positionError = C1.Length();
		angularError = Abs(C2);

		Vec3 C(C1.x, C1.y, C2);
	
		Vec3 impulse;
		if (K.ez.z > 0.0f)
		{
			impulse = -K.Solve33(C);
		}
		else
		{
			Vec2 impulse2 = -K.Solve22(C1);
			impulse.Set(impulse2.x, impulse2.y, 0.0f);
		}

		Vec2 P(impulse.x, impulse.y);

		cA -= mA * P;
		aA -= iA * (Cross(rA, P) + impulse.z);

		cB += mB * P;
		aB += iB * (Cross(rB, P) + impulse.z);
	}

	bodies[m_bodyA].transform.p = cA;
	bodies[m_bodyB].transform.p = cB;
	bodies[m_bodyA].transform.q = phys::Rot(aA);
	bodies[m_bodyB].transform.q = phys::Rot(aB);

	return positionError <= linearSlop && angularError <= angularSlop;
}

Vec2 WeldJoint::GetAnchorA(std::vector<Rigidbody2D>& bodies) const
{
	return bodies[m_bodyA].GetWorldPoint(m_localAnchorA);
}

Vec2 WeldJoint::GetAnchorB(std::vector<Rigidbody2D>& bodies) const
{
	return  bodies[m_bodyB].GetWorldPoint(m_localAnchorB);
}

Vec2 WeldJoint::GetReactionForce(float32 inv_dt) const
{
	Vec2 P(m_impulse.x, m_impulse.y);
	return inv_dt * P;
}

float32 WeldJoint::GetReactionTorque(float32 inv_dt) const
{
	return inv_dt * m_impulse.z;
}

} // namespace phys
