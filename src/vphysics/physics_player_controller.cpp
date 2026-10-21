#include "physics_player_controller.h"

#include "conversion.h"
#include "physics_object.h"

#include <algorithm>
#include <cmath>

static constexpr float PLAYER_ROT_DAMPING = 100.0f;
static constexpr float LOCKED_INERTIA = 1e15f;
static constexpr float MAX_POSITION_ERROR = 24.0f * SOURCE_TO_IVP;
static constexpr double MIN_TARGET_CHANGE = 1e-6;
static constexpr float MIN_ACTIVE_SPEED_SQUARED = 0.1f;
static constexpr float MIN_SPEED_SQUARED = 1e-6f;
static constexpr float MIN_DIRECTION_LENGTH_SQUARED = 1e-10f;
static constexpr float DUPLICATE_PLANE_DOT = 0.99f;
static constexpr int MAX_CLIP_PLANES = 8;
// The wish velocity only carries the per-tick acceleration, so it starves to zero at a
// steady walk.  The servo needs that much authority to close its position error.
static constexpr float MAX_TRACKING_SPEED = 400.0f * SOURCE_TO_IVP;

CPhysicsPlayerController::CPhysicsPlayerController( CPhysicsObject *pObject )
{
	AttachObject( pObject );
}

CPhysicsPlayerController::~CPhysicsPlayerController()
{
	DetachObject();
}

void CPhysicsPlayerController::AttachObject( CPhysicsObject *pObject )
{
	m_pObject = pObject;
	pObject->EnableDrag( false );
	m_flSavedRotDamping = pObject->GetRotDamping();
	m_SavedInertia = pObject->GetInertia();
	pObject->SetRotDamping( PLAYER_ROT_DAMPING );
	// IVP's controlled core never rotated: the hull is axis aligned and a contact against a
	// prop must not be able to tip it onto a corner, where it either wedges or gets ejected.
	// Angular damping alone still lets a contact spin the body up within the step it happens
	// in.  Which hull collides is the game's business (SetVCollisionState).
	pObject->SetInertia( Vector( LOCKED_INERTIA, LOCKED_INERTIA, LOCKED_INERTIA ) );
	AttachToObject();
}

void CPhysicsPlayerController::DetachObject()
{
	if ( !m_pObject )
		return;

	m_pObject->SetRotDamping( m_flSavedRotDamping );
	m_pObject->SetInertia( m_SavedInertia );
	DetachFromObject();
	m_pObject = nullptr;
}

void CPhysicsPlayerController::DetachFromObject()
{
	m_pObject->SetCallbackFlags( m_pObject->GetCallbackFlags() & ~CALLBACK_IS_PLAYER_CONTROLLER );
	m_pObject->DetachController( this );
	m_pGround = nullptr;
}

void CPhysicsPlayerController::AttachToObject()
{
	m_pObject->SetCallbackFlags( m_pObject->GetCallbackFlags() | CALLBACK_IS_PLAYER_CONTROLLER );
	m_pObject->AttachController( this );
}

void CPhysicsPlayerController::Update( const Vector &position, const Vector &velocity, float secondsToArrival, bool, IPhysicsObject *ground )
{
	const DoubleVec3_t target = ToDouble( SourceToIVP( position ) );
	const b3Vec3 targetVelocity = SourceToIVP( velocity );
	m_bUpdated = true;

	const bool bUnchanged = b3LengthSquared( b3Sub( targetVelocity, m_TargetVelocity ) ) < MIN_TARGET_CHANGE && LengthSquared( target - m_TargetPosition ) < MIN_TARGET_CHANGE;

	if ( !bUnchanged )
	{
		m_TargetPosition = target;
		m_TargetVelocity = targetVelocity;
		m_flSecondsToArrival = std::max( secondsToArrival, 0.0f );
		m_pObject->Wake();
	}

	// The servo stays on.  The jump tick reports onground=false with zero wish velocity, and
	// switching the servo off there strands the shadow on the takeoff surface: the game's
	// divergence check then snaps the player straight back down and cancels the jump.
	m_bActive = true;
	if ( velocity.LengthSqr() > MIN_ACTIVE_SPEED_SQUARED )
		MaxSpeed( velocity );

	// The ride anchor follows the player's current position every tick.  Anchoring from a
	// stale target leaves the shadow trailing a frame behind, which rideable props turn into
	// constant snap-backs - the game puts the player back on the shadow whenever it drifts.
	m_pGround = static_cast<CPhysicsObject *>( ground );
	if ( m_pGround )
		m_GroundPosition = m_pGround->IVPToCore( ToFloat( m_TargetPosition - m_pGround->GetCorePosition() ) );
}

bool CPhysicsPlayerController::IsInContact()
{
	if ( !m_pObject->IsCollisionEnabled() )
		return false;

	for ( const CPhysicsEnvironment::ContactNormal_t &contact : m_pObject->GetEnvironment()->GetContactNormals( m_pObject ) )
	{
		const CPhysicsObject *pOther = contact.m_pOther;
		if ( !pOther->IsCollisionEnabled() || !pOther->IsMoveable() )
			continue;

		IPhysicsShadowController *pShadow = pOther->GetShadowController();
		const bool bGameControlled = ( pShadow && !pShadow->IsPhysicallyControlled() ) || ( pOther->GetCallbackFlags() & CALLBACK_IS_PLAYER_CONTROLLER );
		if ( !bGameControlled )
			return true;
	}

	return false;
}

void CPhysicsPlayerController::MaxSpeed( const Vector &maxVelocity )
{
	const b3Vec3 v = SourceToIVP( maxVelocity );
	const b3Vec3 speed = m_pObject->GetCoreVelocity();
	float flLength = 0.0f;
	b3Vec3 direction = v;
	if ( b3LengthSquared( v ) >= MIN_DIRECTION_LENGTH_SQUARED )
	{
		flLength = b3Length( v );
		direction = b3MulSV( 1.0f / flLength, v );
	}

	const float flDot = ( direction.y * speed.y + direction.x * speed.x ) + direction.z * speed.z;
	const b3Vec3 limit = flDot > 0.0f ? b3MulSub( v, flDot * flLength, direction ) : v;
	m_MaxSpeed = b3Abs( limit );
}

void CPhysicsPlayerController::SetObject( IPhysicsObject *pObject )
{
	if ( pObject == m_pObject )
		return;

	DetachObject();
	AttachObject( static_cast<CPhysicsObject *>( pObject ) );
}

int CPhysicsPlayerController::GetShadowPosition( Vector *position, QAngle *angles )
{
	return m_pObject->GetShadowPosition( position, angles );
}

void CPhysicsPlayerController::StepUp( float height )
{
	if ( height != 0.0f )
		m_pObject->StepUp( height );
}

void CPhysicsPlayerController::GetShadowVelocity( Vector *velocity )
{
	// The commanded follow velocity, not the solver's post-step residue.  The game diffs this
	// against the player's velocity to decide whether to adopt the physics position, and the
	// residue lags a step behind every velocity change - a jump trips it and the game cancels
	// the player's own motion, which reads as "no jump while running".
	b3Vec3 v = m_LastCommandedVelocity;
	if ( m_pGround )
		v = b3Sub( v, m_pGround->GetCoreSurfaceVelocity( m_GroundPosition ) );
	*velocity = ToSource( IVPToSource( v ) );
}

IPhysicsObject *CPhysicsPlayerController::GetObject()
{
	return m_pObject;
}

void CPhysicsPlayerController::GetLastImpulse( Vector *pOut )
{
	*pOut = ToSource( IVPToSource( m_LastImpulse ) );
}

void CPhysicsPlayerController::Simulate( CPhysicsObject *pObject, float flTimestep )
{
	if ( !m_bActive )
		return;

	b3Vec3 speed = pObject->GetCoreVelocity();
	b3Vec3 groundVelocity = b3Vec3_zero;
	if ( m_pGround )
	{
		m_TargetPosition = m_pGround->TransformCorePoint( m_GroundPosition );
		groundVelocity = m_pGround->GetCoreSurfaceVelocity( m_GroundPosition );
		speed = b3Sub( speed, groundVelocity );
	}

	const b3Vec3 delta = ToFloat( m_TargetPosition - pObject->GetCoreOrigin() );
	if ( b3LengthSquared( delta ) > MAX_POSITION_ERROR * MAX_POSITION_ERROR )
	{
		if ( !m_pHandler || m_pHandler->ShouldMoveTo( pObject, IVPToSourcePosition( m_TargetPosition ) ) )
		{
			pObject->MoveTo( m_TargetPosition, pObject->GetNextRotation(), true );
			return;
		}
	}

	const DoubleVec3_t gravity = pObject->GetEnvironment()->GetIVPGravity();
	const b3Vec3 gravityStep = {
		static_cast<float>( static_cast<double>( flTimestep ) * gravity.x ),
		static_cast<float>( static_cast<double>( flTimestep ) * gravity.y ),
		static_cast<float>( static_cast<double>( flTimestep ) * gravity.z ),
	};

	float flFraction = 1.0f;
	if ( m_flSecondsToArrival > 0.0f )
		flFraction = std::min( flTimestep / m_flSecondsToArrival, 1.0f );

	const float flLastImpulse = b3Length( m_LastImpulse );
	b3Vec3 limit = m_bUpdated ? m_MaxSpeed : b3Vec3{ flLastImpulse, flLastImpulse, flLastImpulse };
	const float flScale = flFraction / flTimestep;
	if ( b3LengthSquared( speed ) < MIN_SPEED_SQUARED )
		speed = b3Vec3_zero;

	// The wish velocity starves to zero at a steady walk - it only carries the per-tick
	// acceleration - which leaves the servo unable to close its position error against contact
	// friction: the shadow falls behind while the player walks across props and the game snaps
	// the player back to it.  The control term below is the velocity needed to close the error,
	// so the limit has to cover it, capped well below the teleport range.
	const float flNeededX = std::fabs( delta.x ) * flScale;
	const float flNeededY = std::fabs( delta.y ) * flScale;
	const float flNeededZ = std::fabs( delta.z ) * flScale;
	if ( flNeededX > limit.x )
		limit.x = std::min( flNeededX, MAX_TRACKING_SPEED );
	if ( flNeededY > limit.y )
		limit.y = std::min( flNeededY, MAX_TRACKING_SPEED );
	if ( flNeededZ > limit.z )
		limit.z = std::min( flNeededZ, MAX_TRACKING_SPEED );

	const auto control = [flScale]( float flSpeed, float flDelta, float flLimit ) {
		const float flAcceleration = flSpeed * -1.0f + flScale * flDelta;
		if ( std::fabs( flAcceleration ) >= flLimit )
			return flAcceleration < 0.0f ? -flLimit : flLimit;
		return flAcceleration;
	};
	const b3Vec3 acceleration = { control( speed.x, delta.x, limit.x ), control( speed.y, delta.y, limit.y ), control( speed.z, delta.z, limit.z ) };

	speed = b3Add( b3Add( speed, acceleration ), groundVelocity );
	if ( m_bUpdated )
		m_LastImpulse = acceleration;
	m_bUpdated = false;
	pObject->SetCoreVelocity( speed );

	bool bStanding;
	ClipToContacts( pObject, bStanding );
	if ( bStanding && m_LastImpulse.y >= 0.0f )
	{
		const float flGravityStep = b3Length( gravityStep );
		speed = pObject->GetCoreVelocity();
		speed.y += flGravityStep - m_LastImpulse.y;
		pObject->SetCoreVelocity( speed );
		m_LastImpulse.y = flGravityStep;
	}

	// The velocity the servo actually commanded, after the contact clipping.
	m_LastCommandedVelocity = pObject->GetCoreVelocity();

	m_flSecondsToArrival -= flTimestep;
	if ( m_flSecondsToArrival < 0.0f )
		m_flSecondsToArrival = 0.0f;
}

void CPhysicsPlayerController::ClipToContacts( CPhysicsObject *pObject, bool &bStanding )
{
	const b3Vec3 speed = pObject->GetCoreVelocity();
	const Vector velocity = ToSource( IVPToSource( speed ) );

	float flPushSpeed = m_flPushSpeedLimit;
	const float flInvMass = pObject->GetInvMass();
	Vector planes[MAX_CLIP_PLANES];
	int nPlanes = 0;
	bStanding = false;
	for ( const CPhysicsEnvironment::ContactNormal_t &contact : pObject->GetEnvironment()->GetContactNormals( pObject ) )
	{
		const Vector &normal = contact.m_Normal;
		if ( normal.z < STANDING_NORMAL_Z )
		{
			// Ground.  A multi-hull prop sags under load and reports several slightly tilted
			// ground normals, and against an unpushable surface the zero push allowance turns
			// their clamps into a full motion lock - the game reads that as being glued to the
			// prop.  Slope handling belongs to the movement code.
			bStanding = true;
			continue;
		}

		if ( !contact.m_pOther->IsMoveable() || contact.m_pOther->GetMass() > m_flPushMassLimit )
			flPushSpeed = 0.0f;

		if ( !( flPushSpeed < contact.m_flNormalForce * flInvMass + ( ( normal.y * velocity.y + normal.x * velocity.x ) + normal.z * velocity.z ) ) || nPlanes >= MAX_CLIP_PLANES )
			continue;

		if ( std::none_of( planes, planes + nPlanes, [&]( const Vector &plane ) { return DotProduct( normal, plane ) > DUPLICATE_PLANE_DOT; } ) )
			planes[nPlanes++] = normal;
	}

	Vector clipped = velocity;
	if ( nPlanes == 1 )
	{
		const float flDot = DotProduct( planes[0], velocity );
		if ( flPushSpeed < flDot )
			clipped = velocity + planes[0] * ( flPushSpeed - flDot );
	}
	else if ( nPlanes == 2 )
	{
		const Vector crease = CrossProduct( planes[0], planes[1] );
		clipped = crease * DotProduct( crease, velocity );
	}
	else if ( nPlanes >= 3 && std::any_of( planes, planes + nPlanes, [&]( const Vector &plane ) { return DotProduct( plane, velocity ) > 0.0f; } ) )
	{
		clipped.Init();
	}

	if ( nPlanes > 0 )
	{
		const b3Vec3 change = SourceToIVP( clipped - velocity );
		pObject->SetCoreVelocity( b3Add( speed, change ) );
		m_LastImpulse = b3Add( m_LastImpulse, change );
	}
}

void CPhysicsPlayerController::ObjectDestroyed( CPhysicsObject * )
{
	m_pObject = nullptr;
	m_pGround = nullptr;
}

void CPhysicsPlayerController::GroundDestroyed( const CPhysicsObject *pObject )
{
	if ( m_pGround == pObject )
		m_pGround = nullptr;
}
