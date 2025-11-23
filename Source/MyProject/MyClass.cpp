#include "MyClass.h"
#include "Async/ParallelFor.h"
#include "Engine/World.h"
#include "DrawDebugHelpers.h" 

AMyClass::AMyClass()
{
    PrimaryActorTick.bCanEverTick = true;

    BoidMeshComponent = CreateDefaultSubobject<UInstancedStaticMeshComponent>(TEXT("BoidMesh"));
    RootComponent = BoidMeshComponent;

    WorldBounds = FBox(FVector(-3000), FVector(3000));

    BoidMeshComponent->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    BoidMeshComponent->SetGenerateOverlapEvents(false);
    BoidMeshComponent->SetCastShadow(false);
}

void AMyClass::BeginPlay()
{
    Super::BeginPlay();
    InitializeBoids();
}

void AMyClass::InitializeBoids()
{
    BoidData.SetNum(BoidCount);
    RenderTransforms.SetNum(BoidCount);
    BoidMeshComponent->ClearInstances();

    GridCellSize = Settings.PerceptionRadius > 0 ? Settings.PerceptionRadius : 500.0f;
    CachedMeshRotationOffset = Settings.MeshRotationOffset.Quaternion();

    UWorld* World = GetWorld();

    for (int32 i = 0; i < BoidCount; i++)
    {
        FVector SpawnPos;
        bool bValidPosition = false;
        int32 Attempts = 0;

        // Retry up to 10 times to find a spot not inside a wall/cube
        while (!bValidPosition && Attempts < 10)
        {
            SpawnPos = GetActorLocation() + FVector(
                FMath::RandRange(-SpawnBounds.X, SpawnBounds.X),
                FMath::RandRange(-SpawnBounds.Y, SpawnBounds.Y),
                FMath::RandRange(-SpawnBounds.Z, SpawnBounds.Z)
            );

            // Perform a sphere overlap check (Radius 50) against static geometry
            if (World)
            {
                FCollisionQueryParams QueryParams;
                bool bHitWall = World->OverlapBlockingTestByChannel(
                    SpawnPos,
                    FQuat::Identity,
                    ECC_WorldStatic,
                    FCollisionShape::MakeSphere(50.0f),
                    QueryParams
                );
                bValidPosition = !bHitWall;
            }
            else
            {
                bValidPosition = true;
            }

            Attempts++;
        }

        FVector Velocity = FMath::VRand() * FMath::RandRange(Settings.MinSpeed, Settings.MaxSpeed);
        
        BoidData[i] = { SpawnPos, Velocity, FVector::ZeroVector };

        // Apply Mesh Rotation Offset here as well
        FQuat Rotation = Velocity.ToOrientationQuat() * CachedMeshRotationOffset;
        RenderTransforms[i] = FTransform(Rotation, SpawnPos, FVector::OneVector);
        BoidMeshComponent->AddInstance(RenderTransforms[i]);
    }
}

void AMyClass::RebuildGrid()
{
    SpatialGrid.Empty(BoidCount);

    for (int32 i = 0; i < BoidCount; i++)
    {
        FIntVector GridCoord;
        GridCoord.X = FMath::FloorToInt(BoidData[i].Position.X / GridCellSize);
        GridCoord.Y = FMath::FloorToInt(BoidData[i].Position.Y / GridCellSize);
        GridCoord.Z = FMath::FloorToInt(BoidData[i].Position.Z / GridCellSize);

        SpatialGrid.FindOrAdd(GridCoord).Add(i);
    }
}

FVector AMyClass::CalculateObstacleAvoidance(const FVector& Pos, const FVector& Forward, const UWorld* World) const
{
    FHitResult Hit;
    FVector TraceStart = Pos;
    FVector TraceEnd = Pos + (Forward * Settings.PerceptionRadius);

    FCollisionQueryParams QueryParams;
    QueryParams.bTraceComplex = false;

    if (World->LineTraceSingleByChannel(Hit, TraceStart, TraceEnd, ECC_WorldStatic, QueryParams))
    {
        return Hit.ImpactNormal * Settings.ObstacleAvoidanceWeight * 100.0f;
    }

    return FVector::ZeroVector;
}

void AMyClass::Tick(float DeltaTime)
{
    Super::Tick(DeltaTime);

    if (BoidCount <= 0) return;

    RebuildGrid();

    // Update cached rotation in case user changed it in editor
    CachedMeshRotationOffset = Settings.MeshRotationOffset.Quaternion();

    FVector TargetPos = TargetActor ? TargetActor->GetActorLocation() : FVector::ZeroVector;
    bool bHasTarget = TargetActor != nullptr;
    FVector ActorLocation = GetActorLocation();
    UWorld* World = GetWorld();
    bool bDraw = bDebugDraw;

    // Capture CachedMeshRotationOffset by value for thread safety
    FQuat MeshOffset = CachedMeshRotationOffset;

    ParallelFor(BoidCount, [&](int32 i)
        {
            FBoidData& CurrentBoid = BoidData[i];

            FVector Separation = FVector::ZeroVector;
            FVector Alignment = FVector::ZeroVector;
            FVector Cohesion = FVector::ZeroVector;
            int32 NeighborsCount = 0;

            FIntVector GridCoord;
            GridCoord.X = FMath::FloorToInt(CurrentBoid.Position.X / GridCellSize);
            GridCoord.Y = FMath::FloorToInt(CurrentBoid.Position.Y / GridCellSize);
            GridCoord.Z = FMath::FloorToInt(CurrentBoid.Position.Z / GridCellSize);

            for (int32 x = -1; x <= 1; x++)
            {
                for (int32 y = -1; y <= 1; y++)
                {
                    for (int32 z = -1; z <= 1; z++)
                    {
                        FIntVector NeighborCoord = GridCoord + FIntVector(x, y, z);
                        if (const TArray<int32>* CellBoids = SpatialGrid.Find(NeighborCoord))
                        {
                            for (int32 NeighborIndex : *CellBoids)
                            {
                                if (i == NeighborIndex) continue;

                                const FBoidData& Neighbor = BoidData[NeighborIndex];
                                float DistSq = FVector::DistSquared(CurrentBoid.Position, Neighbor.Position);
                                float PerceptionSq = Settings.PerceptionRadius * Settings.PerceptionRadius;

                                if (DistSq < PerceptionSq)
                                {
                                    Cohesion += Neighbor.Position;
                                    Alignment += Neighbor.Velocity;

                                    if (DistSq < (Settings.AvoidanceRadius * Settings.AvoidanceRadius))
                                    {
                                        FVector Push = CurrentBoid.Position - Neighbor.Position;
                                        Separation += Push.GetSafeNormal() / (FMath::Sqrt(DistSq) + 0.001f);
                                    }

                                    NeighborsCount++;

                                    if (bDraw && i == 0)
                                    {
                                        DrawDebugLine(World, CurrentBoid.Position, Neighbor.Position, FColor::Green, false, -1.0f, 0, 1.0f);
                                    }
                                }
                            }
                        }
                    }
                }
            }

            if (NeighborsCount > 0)
            {
                Cohesion /= NeighborsCount;
                Cohesion = (Cohesion - CurrentBoid.Position).GetSafeNormal();

                Alignment /= NeighborsCount;
                Alignment = Alignment.GetSafeNormal();

                Separation = Separation.GetSafeNormal();
            }

            FVector BoundForce = FVector::ZeroVector;
            FVector RelPos = CurrentBoid.Position - ActorLocation;

            if (!WorldBounds.IsInside(RelPos))
            {
                BoundForce = (ActorLocation - CurrentBoid.Position).GetSafeNormal() * 5.0f;
            }

            FVector ObsForce = CalculateObstacleAvoidance(CurrentBoid.Position, CurrentBoid.Velocity.GetSafeNormal(), World);

            FVector TargetForce = FVector::ZeroVector;
            if (bHasTarget)
            {
                TargetForce = (TargetPos - CurrentBoid.Position).GetSafeNormal();
            }

            FVector Acceleration = (Separation * Settings.SeparationWeight) +
                (Cohesion * Settings.CohesionWeight) +
                (Alignment * Settings.AlignmentWeight) +
                (BoundForce * 3.0f) +
                (ObsForce)+
                (TargetForce * Settings.TargetWeight);

            CurrentBoid.Velocity += Acceleration * Settings.TurnSpeed * DeltaTime;

            float CurrentSpeed = CurrentBoid.Velocity.Size();
            if (CurrentSpeed < Settings.MinSpeed) CurrentBoid.Velocity = CurrentBoid.Velocity.GetSafeNormal() * Settings.MinSpeed;
            if (CurrentSpeed > Settings.MaxSpeed) CurrentBoid.Velocity = CurrentBoid.Velocity.GetSafeNormal() * Settings.MaxSpeed;

            CurrentBoid.Position += CurrentBoid.Velocity * DeltaTime;

            // FIX: Apply the Mesh Rotation Offset to the look-at rotation
            FQuat Rotation = CurrentBoid.Velocity.ToOrientationQuat() * MeshOffset;
            RenderTransforms[i] = FTransform(Rotation, CurrentBoid.Position, FVector::OneVector);

            if (bDraw && i == 0)
            {
                DrawDebugSphere(World, CurrentBoid.Position, Settings.PerceptionRadius, 12, FColor::Red, false, -1.0f, 0, 1.0f);
            }
        });

    BoidMeshComponent->BatchUpdateInstancesTransforms(0, RenderTransforms, true, true);
}