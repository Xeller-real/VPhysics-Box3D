
#include "vbox_controller_player.h"

#include "cbase.h"
#include "vbox_environment.h"
#include "vbox_object.h"

// memdbgon must be the last include file in a .cpp file!!!
#include "tier0/memdbgon.h"

static ConVar vbox_player_debug(
    "vbox_player_debug", "0", FCVAR_NONE, "Spew player physics controller state (target/error/velocity/contacts).");

//-------------------------------------------------------------------------------------------------
// Player controller. The shadow is a real dynamic object;
// the controller servos its velocity to the game's position and limits how hard it may drive
// into contacts (that limit is what makes pushing respect mass).
//-------------------------------------------------------------------------------------------------
// A contact normal.z below this (pointing down out of the surface the body rests on) counts as ground.
static constexpr float kGroundNormalZ = -0.7f;

// The other object in a body's contact; also reports whether pSelf is side A (manifold normals point A -> B).
static Box3DPhysicsObject* ContactOther(const b3ContactData& contact, Box3DPhysicsObject* pSelf, bool* pSelfIsA = nullptr)
{
    Box3DPhysicsObject* pA = static_cast<Box3DPhysicsObject*>(b3Body_GetUserData(b3Shape_GetBody(contact.shapeIdA)));
    const bool bSelfIsA = pA == pSelf;
    if (pSelfIsA)
        *pSelfIsA = bSelfIsA;
    return bSelfIsA ? static_cast<Box3DPhysicsObject*>(b3Body_GetUserData(b3Shape_GetBody(contact.shapeIdB))) : pA;
}

static void ComputeController(
    Vector& vCurrentSpeed, const Vector& vDelta, const Vector& vMaxSpeed, float flScaleDelta, float flDamping,
    Vector* pOutImpulse)
{
    Vector vAcceleration = vDelta * flScaleDelta;

    if (vCurrentSpeed.LengthSqr() < 1e-6f)
        vCurrentSpeed = vec3_origin;

    vAcceleration += vCurrentSpeed * -flDamping;

    for (int i = 0; i < 3; i++)
    {
        if (fabsf(vAcceleration[i]) < vMaxSpeed[i])
            continue;
        vAcceleration[i] = vAcceleration[i] < 0.0f ? -vMaxSpeed[i] : vMaxSpeed[i];
    }

    vCurrentSpeed += vAcceleration;
    if (pOutImpulse)
        *pOutImpulse = vAcceleration;
}

// Contact normals the controller may not drive into faster than the push speed limit.
class CNormalList
{
public:
    void AddNormal(const Vector& vecNormal)
    {
        if (m_nCount == MAX_NORMALS)
            return;
        for (int i = 0; i < m_nCount; i++)
        {
            if (DotProduct(m_Normals[i], vecNormal) > 0.99f)
                return;
        }
        m_Normals[m_nCount++] = vecNormal;
    }

    Vector ClampVector(const Vector& vecIn, float flLimitVel)
    {
        if (m_nCount > 2)
        {
            for (int i = 0; i < m_nCount; i++)
            {
                if (DotProduct(vecIn, m_Normals[i]) > 0.0f)
                    return vec3_origin;
            }
        }
        else if (m_nCount == 2)
        {
            Vector vecCrease;
            CrossProduct(m_Normals[0], m_Normals[1], vecCrease);
            return vecCrease * DotProduct(vecIn, vecCrease);
        }
        else if (m_nCount == 1)
        {
            const float flDot = DotProduct(vecIn, m_Normals[0]);
            if (flDot > flLimitVel)
                return vecIn + m_Normals[0] * (flLimitVel - flDot);
        }
        return vecIn;
    }

private:
    static constexpr int MAX_NORMALS = 8;
    Vector m_Normals[MAX_NORMALS];
    int m_nCount = 0;
};

Box3DPhysicsPlayerController::Box3DPhysicsPlayerController(Box3DPhysicsObject* pObject)
{
    SetObjectInternal(pObject);
}

Box3DPhysicsPlayerController::~Box3DPhysicsPlayerController()
{
    SetObjectInternal(nullptr);
}

void Box3DPhysicsPlayerController::SetObjectInternal(Box3DPhysicsObject* pObject)
{
    if (m_pObject == pObject)
        return;

    if (m_pObject)
    {
        const b3BodyId oldId = m_pObject->GetBodyID();
        if (b3Body_IsValid(oldId))
        {
            // Motion locks would recompute mass from shape densities here, so restore the saved
            // mass data (mass + inertia) directly instead.
            b3Body_EnableSleep(oldId, m_bSavedSleepEnabled);
            if (m_savedMassData.mass > 0.0f)
                b3Body_SetMassData(oldId, m_savedMassData);
        }
        m_pObject->SetCallbackFlags(m_pObject->GetCallbackFlags() & ~CALLBACK_IS_PLAYER_CONTROLLER);
    }

    m_pObject = pObject;
    SetGround(nullptr);

    if (m_pObject)
    {
        const b3BodyId bodyId = m_pObject->GetBodyID();

        // The game's player hull is axis-aligned and IVP's controlled core never rotated. Give the
        // shadow effectively unbounded rotational inertia - 1e15 inverts to a clean ~zero in float,
        // the same trick shadow controllers use - so contact impulses against props can't tip it
        // onto its corners (a tipped corner digs in and either wedges or gets ejected). Angular
        // damping alone lets contacts spin the body up within a step before it damps back down.
        // Which hull collides is the game's business (EnableCollisions via SetVCollisionState).
        m_pObject->EnableDrag(false);
        m_savedMassData = b3Body_GetMassData(bodyId);

        b3MassData massData = m_savedMassData;
        massData.inertia = b3Matrix3{};
        massData.inertia.cx.x = massData.inertia.cy.y = massData.inertia.cz.z = 1e15f;
        b3Body_SetMassData(bodyId, massData);

        // A sleeping shadow stops tracking its target and serves stale contact data, which reads as
        // "stuck" to the game; controlled cores never slept in IVP.
        m_bSavedSleepEnabled = b3Body_IsSleepEnabled(bodyId);
        b3Body_EnableSleep(bodyId, false);

        m_pObject->SetCallbackFlags(m_pObject->GetCallbackFlags() | CALLBACK_IS_PLAYER_CONTROLLER);
    }
}

void Box3DPhysicsPlayerController::SetGround(Box3DPhysicsObject* pGround)
{
    m_pGround = pGround;
}

void Box3DPhysicsPlayerController::ClearGround(Box3DPhysicsObject* pObject)
{
    if (m_pGround == pObject)
        m_pGround = nullptr;
}

void Box3DPhysicsPlayerController::Update(
    const Vector& position, const Vector& velocity, float secondsToArrival, bool onground, IPhysicsObject* ground)
{
    m_updatedSinceLast = true;

    const bool bIdle = velocity.LengthSqr() <= 0.1f;

    // Keep the servo alive through everything. The jump tick reports onground=false with zero wish
    // velocity - disabling there strands the shadow on the takeoff surface, and the game's
    // divergence check (with still-warm contact data) snaps the player straight back down,
    // cancelling the jump. IVP's controlled core never stopped following.
    m_enable = true;
    if (!bIdle)
        MaxSpeed(velocity);

    // If neither the command nor the target changed since last update, the stored
    // target/speed/arrival state is still valid - don't disturb it.
    const bool bUnchanged = (velocity - m_currentSpeed).LengthSqr() < 1e-6f && (position - m_targetPosition).LengthSqr() < 1e-6f;

    SetGround(static_cast<Box3DPhysicsObject*>(ground));

    if (!bUnchanged)
    {
        m_targetPosition = position;
        m_currentSpeed = velocity;
        m_secondsToArrival = secondsToArrival < 0.0f ? 0.0f : secondsToArrival;

        if (m_pObject)
            b3Body_SetAwake(m_pObject->GetBodyID(), true);
    }

    // Anchor the ride point to this tick's target (never a stale one), so the servo tracks the
    // player exactly rather than lagging a frame behind - the game snaps the player back to the
    // shadow whenever it drifts too far.
    if (m_pGround)
        m_pGround->WorldToLocal(&m_groundPosition, m_targetPosition);

    if (vbox_player_debug.GetBool())
    {
        Vector vBodyPos(0, 0, 0), vBodyVel(0, 0, 0);
        if (m_pObject)
        {
            m_pObject->GetPosition(&vBodyPos, nullptr);
            m_pObject->GetVelocity(&vBodyVel, nullptr);
        }
        Msg("VBoxP.Upd: en=%d idle=%d gnd=%d gndMass=%.0f onGnd=%d pos=(%.1f %.1f %.1f) wish=(%.1f %.1f %.1f) body=(%.1f %.1f %.1f) bvel=(%.1f %.1f %.1f)\n",
            m_enable ? 1 : 0, bIdle ? 1 : 0, m_pGround ? 1 : 0,
            ground ? ground->GetMass() : -1.0f, onground ? 1 : 0,
            position.x, position.y, position.z, velocity.x, velocity.y, velocity.z,
            vBodyPos.x, vBodyPos.y, vBodyPos.z, vBodyVel.x, vBodyVel.y, vBodyVel.z);
    }
}

void Box3DPhysicsPlayerController::SetEventHandler(IPhysicsPlayerControllerEvent* handler)
{
    m_pHandler = handler;
}

static bool IsControlledByGame(Box3DPhysicsObject* pObject)
{
    IPhysicsShadowController* pShadow = pObject->GetShadowController();
    if (pShadow && !pShadow->IsPhysicallyControlled())
        return true;

    return (pObject->GetCallbackFlags() & CALLBACK_IS_PLAYER_CONTROLLER) != 0;
}

bool Box3DPhysicsPlayerController::IsInContact()
{
    if (!m_pObject || !m_pObject->IsCollisionEnabled())
        return false;

    b3ContactData contacts[32];
    const int nCount = b3Body_GetContactData(m_pObject->GetBodyID(), contacts, 32);
    for (int i = 0; i < nCount; i++)
    {
        bool bTouching = false;
        for (int j = 0; j < contacts[i].manifoldCount; j++)
            bTouching |= contacts[i].manifolds[j].pointCount > 0;
        if (!bTouching)
            continue;

        Box3DPhysicsObject* pOther = ContactOther(contacts[i], m_pObject);
        if (!pOther || !pOther->IsCollisionEnabled() || !pOther->IsMoveable())
            continue;

        // Skip game-controlled shadow objects; we want physically simulated contact.
        if (IsControlledByGame(pOther))
            continue;

        return true;
    }
    return false;
}

void Box3DPhysicsPlayerController::MaxSpeed(const Vector& maxVelocity)
{
    if (!m_pObject)
        return;

    Vector vCurrentVelocity;
    m_pObject->GetVelocity(&vCurrentVelocity, nullptr);

    Vector vDirection = maxVelocity;
    const float flLength = VectorNormalize(vDirection);

    Vector vAvailable = maxVelocity;
    const float flDot = DotProduct(vDirection, vCurrentVelocity);
    if (flDot > 0.0f)
        vAvailable -= vDirection * (flDot * flLength);

    m_maxSpeed = Vector(fabsf(vAvailable.x), fabsf(vAvailable.y), fabsf(vAvailable.z));
}

void Box3DPhysicsPlayerController::SetObject(IPhysicsObject* pObject)
{
    SetObjectInternal(static_cast<Box3DPhysicsObject*>(pObject));
}

int Box3DPhysicsPlayerController::GetShadowPosition(Vector* position, QAngle* angles)
{
    if (m_pObject)
        m_pObject->GetPosition(position, angles);
    return 1;
}

void Box3DPhysicsPlayerController::StepUp(float height)
{
    if (height == 0.0f || !m_pObject)
        return;

    Vector vPos;
    QAngle qAngles;
    m_pObject->GetPosition(&vPos, &qAngles);
    vPos.z += height;
    m_pObject->SetPosition(vPos, qAngles, true);
}

void Box3DPhysicsPlayerController::Jump()
{
}

void Box3DPhysicsPlayerController::GetShadowVelocity(Vector* velocity)
{
    if (!velocity || !m_pObject)
        return;

    // Report the commanded follow velocity, not the solver's post-step residue. The game diffs
    // this against the player's velocity to decide whether to adopt the physics position, and the
    // residue lags one simulation step behind every velocity change - a jump trips it and the game
    // cancels the player's own motion (no jump while running).
    *velocity = m_lastCommandedVelocity;

    if (m_pGround)
    {
        Vector vGroundPoint;
        m_pGround->LocalToWorld(&vGroundPoint, m_groundPosition);
        Vector vBaseVelocity;
        m_pGround->GetVelocityAtPoint(vGroundPoint, &vBaseVelocity);
        *velocity -= vBaseVelocity;
    }
}

IPhysicsObject* Box3DPhysicsPlayerController::GetObject()
{
    return m_pObject;
}

void Box3DPhysicsPlayerController::GetLastImpulse(Vector* pOut)
{
    if (pOut)
        *pOut = m_lastImpulse;
}

void Box3DPhysicsPlayerController::SetPushMassLimit(float maxPushMass)
{
    m_pushableMassLimit = maxPushMass;
}

void Box3DPhysicsPlayerController::SetPushSpeedLimit(float maxPushSpeed)
{
    m_pushableSpeedLimit = maxPushSpeed;
}

float Box3DPhysicsPlayerController::GetPushMassLimit()
{
    return m_pushableMassLimit;
}

float Box3DPhysicsPlayerController::GetPushSpeedLimit()
{
    return m_pushableSpeedLimit;
}

bool Box3DPhysicsPlayerController::WasFrozen()
{
    return false;
}

int Box3DPhysicsPlayerController::TryTeleportObject()
{
    if (m_pHandler && !m_pHandler->ShouldMoveTo(m_pObject, m_targetPosition))
        return 0;

    QAngle qAngles;
    m_pObject->GetPosition(nullptr, &qAngles);

    if (m_pObject->IsCollisionEnabled())
    {
        m_pObject->EnableCollisions(false);
        m_pObject->SetPosition(m_targetPosition, qAngles, true);
        m_pObject->EnableCollisions(true);
    }
    else
    {
        m_pObject->SetPosition(m_targetPosition, qAngles, true);
    }
    return 1;
}

void Box3DPhysicsPlayerController::OnPreSimulate(float flDeltaTime)
{
    if (!m_pObject || !m_enable || flDeltaTime <= 0.0f)
        return;

    const b3BodyId bodyId = m_pObject->GetBodyID();
    if (!b3Body_IsAwake(bodyId))
        return;

    // With ~zero inverse inertia contacts barely induce spin, but bleed off anything residual so
    // the shadow never carries rotation into the next step.
    const b3Vec3 zeroAngular = { 0.0f, 0.0f, 0.0f };
    b3Body_SetAngularVelocity(bodyId, zeroAngular);

    Vector vPosition, vSpeed;
    m_pObject->GetPosition(&vPosition, nullptr);
    m_pObject->GetVelocity(&vSpeed, nullptr);

    // Ride a moving ground object: keep the target at the stored ground-local point and servo in
    // the ground's reference frame.
    Vector vBaseVelocity = vec3_origin;
    if (m_pGround)
    {
        m_pGround->LocalToWorld(&m_targetPosition, m_groundPosition);
        m_pGround->GetVelocityAtPoint(m_targetPosition, &vBaseVelocity);
        vSpeed -= vBaseVelocity;
    }

    const Vector vDeltaPos = m_targetPosition - vPosition;

    if (vDeltaPos.LengthSqr() > m_maxDeltaPosition * m_maxDeltaPosition)
    {
        if (TryTeleportObject())
        {
            // IVP modifies core speed in place, so the ground base-velocity subtraction
            // persists across the teleport.
            b3Body_SetLinearVelocity(bodyId, SourceToBox::Distance(vSpeed));
            m_lastCommandedVelocity = vSpeed;
            return;
        }
    }

    float flFraction = 1.0f;
    if (m_secondsToArrival > 0.0f)
        flFraction = Min(flDeltaTime / m_secondsToArrival, 1.0f);

    if (!m_updatedSinceLast)
    {
        // No game update since the last step: the error estimate is stale, so cap the impulse to
        // the last known good one.
        const float flLen = m_lastImpulse.Length();
        ComputeController(vSpeed, vDeltaPos, Vector(flLen, flLen, flLen), flFraction / flDeltaTime, m_dampFactor, nullptr);
    }
    else
    {
        // The wish-velocity budget starves to zero at a steady walk (outWishVel only carries the
        // per-tick acceleration), which leaves the shadow unable to close position error against
        // contact friction - it falls behind while walking across props and the game snaps the
        // player back to it. Guarantee enough authority to reach the target this frame, capped
        // well below teleport range.
        Vector vClampSpeed = m_maxSpeed;
        constexpr float kMaxTrackingSpeed = 400.0f;
        const Vector vNeeded = vDeltaPos * (flFraction / flDeltaTime);
        for (int i = 0; i < 3; i++)
        {
            const float flNeed = fabsf(vNeeded[i]);
            if (flNeed > vClampSpeed[i])
                vClampSpeed[i] = Min(flNeed, kMaxTrackingSpeed);
        }

        ComputeController(vSpeed, vDeltaPos, vClampSpeed, flFraction / flDeltaTime, m_dampFactor, &m_lastImpulse);
    }
    vSpeed += vBaseVelocity;
    m_updatedSinceLast = false;

    // Limit how fast the controller drives into its contacts: unmoveable or too-heavy objects can't
    // be pushed at all, everything else at most at the push speed limit.
    const float flMass = m_pObject->GetMass();
    const float flInvMass = flMass > 0.0f ? 1.0f / flMass : 0.0f;
    float flLimitVel = m_pushableSpeedLimit;
    bool bGround = false;
    CNormalList normalList;

    b3ContactData contacts[32];
    const int nCount = b3Body_GetContactData(bodyId, contacts, 32);
    for (int i = 0; i < nCount; i++)
    {
        bool bSelfIsA;
        Box3DPhysicsObject* pOther = ContactOther(contacts[i], m_pObject, &bSelfIsA);

        for (int j = 0; j < contacts[i].manifoldCount; j++)
        {
            const b3Manifold& manifold = contacts[i].manifolds[j];
            if (manifold.pointCount <= 0)
                continue;

            // The manifold normal points A -> B; orient it from the player into the other object.
            Vector vecNormal = BoxToSource::Unitless(manifold.normal);
            if (!bSelfIsA)
                vecNormal = -vecNormal;

            // Anything steeper than the walkable-slope limit carries the player: it is ground, so
            // never drive-block against it. Multi-hull props sag under load and report several
            // slightly tilted "ground" normals; with an unpushable (heavy) surface the zero push
            // allowance turns their clamps into a full motion lock - the player reads that as being
            // glued to the prop. Slope handling belongs to the game's movement code.
            if (vecNormal.z < kGroundNormalZ)
            {
                bGround = true;
                continue;
            }

            if (!pOther || !pOther->IsMoveable() || pOther->GetMass() > m_pushableMassLimit)
                flLimitVel = 0.0f;

            float flImpulse = 0.0f;
            for (int p = 0; p < manifold.pointCount; p++)
                flImpulse = Max(flImpulse, manifold.points[p].totalNormalImpulse);

            const float flPushSpeed = DotProduct(vSpeed, vecNormal);
            const float flContactVel = BoxToSource::Distance(flImpulse * flInvMass);
            if (flPushSpeed + flContactVel > flLimitVel)
                normalList.AddNormal(vecNormal);
        }
    }

    const Vector vLimit = normalList.ClampVector(vSpeed, flLimitVel) - vSpeed;
    vSpeed += vLimit;
    m_lastImpulse += vLimit;

    if (bGround)
    {
        // On the ground, press down with exactly one step of gravity and no more.
        const b3Vec3 vGravity = b3World_GetGravity(m_pObject->GetEnvironment()->GetWorldId());
        const float flGravDt = BoxToSource::Distance(sqrtf(b3Dot(vGravity, vGravity))) * flDeltaTime;
        if (m_lastImpulse.z <= 0.0f)
        {
            const float flDelta = -flGravDt - m_lastImpulse.z;
            vSpeed.z += flDelta;
            m_lastImpulse.z += flDelta;
        }
    }

    m_lastCommandedVelocity = vSpeed;
    b3Body_SetLinearVelocity(bodyId, SourceToBox::Distance(vSpeed));

    m_secondsToArrival = Max(m_secondsToArrival - flDeltaTime, 0.0f);

    if (vbox_player_debug.GetBool())
    {
        Vector vBodyPos(0, 0, 0);
        m_pObject->GetPosition(&vBodyPos, nullptr);
        const Vector vDelta = m_targetPosition - vBodyPos;
        Msg("VBoxP.Sim: dpos=(%.1f %.1f %.1f) cmd=(%.1f %.1f %.1f) gnd=%d limit=%.1f contacts=%d",
            vDelta.x, vDelta.y, vDelta.z, vSpeed.x, vSpeed.y, vSpeed.z,
            bGround ? 1 : 0, flLimitVel, nCount);
        for (int i = 0; i < Min(nCount, 4); i++)
        {
            bool bSelfIsA;
            Box3DPhysicsObject* pOther = ContactOther(contacts[i], m_pObject, &bSelfIsA);
            Msg(" | c%d %s", i, pOther ? (pOther->IsMoveable() ? "mov" : "fix") : "null");
            if (pOther)
                Msg("m%.0f", pOther->GetMass());
            for (int j = 0; j < contacts[i].manifoldCount && j < 2; j++)
            {
                const b3Manifold& m = contacts[i].manifolds[j];
                if (m.pointCount <= 0)
                    continue;
                Vector n = BoxToSource::Unitless(m.normal);
                if (!bSelfIsA)
                    n = -n;
                Msg(" n=(%.2f %.2f %.2f)p%d", n.x, n.y, n.z, m.pointCount);
            }
        }
        Msg("\n");
    }
}
