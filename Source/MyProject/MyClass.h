#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Math/IntVector.h"
#include "MyClass.generated.h"

USTRUCT(BlueprintType)
struct FBoidSettings
{
    GENERATED_BODY()

    // Fix for meshes that don't face +X (Forward).
    // For a default UE Cone (points Up +Z), try Pitch = -90.0
    UPROPERTY(EditAnywhere, Category = "Visuals")
    FRotator MeshRotationOffset = FRotator::ZeroRotator; 

    // Radii - Increased for better detection
    UPROPERTY(EditAnywhere, Category = "Boids")
    float PerceptionRadius = 500.0f;

    UPROPERTY(EditAnywhere, Category = "Boids")
    float AvoidanceRadius = 200.0f;

    // Weights - Tuned for flocking
    UPROPERTY(EditAnywhere, Category = "Boids")
    float SeparationWeight = 2.0f;

    UPROPERTY(EditAnywhere, Category = "Boids")
    float CohesionWeight = 1.0f;

    UPROPERTY(EditAnywhere, Category = "Boids")
    float AlignmentWeight = 1.0f;

    UPROPERTY(EditAnywhere, Category = "Boids")
    float TargetWeight = 1.5f;

    UPROPERTY(EditAnywhere, Category = "Boids")
    float ObstacleAvoidanceWeight = 10.0f;

    // Movement
    UPROPERTY(EditAnywhere, Category = "Boids")
    float MinSpeed = 300.0f;

    UPROPERTY(EditAnywhere, Category = "Boids")
    float MaxSpeed = 800.0f;

    // Force Multiplier: Needs to be high to overcome momentum
    UPROPERTY(EditAnywhere, Category = "Boids")
    float TurnSpeed = 2000.0f;
};

struct FBoidData
{
    FVector Position;
    FVector Velocity;
    FVector Acceleration;
};

UCLASS()
class MYPROJECT_API AMyClass : public AActor
{
    GENERATED_BODY()

public:
    AMyClass();

protected:
    virtual void BeginPlay() override;
    virtual void Tick(float DeltaTime) override;

public:
    // Components
    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Components")
    UInstancedStaticMeshComponent* BoidMeshComponent;

    // Settings
    UPROPERTY(EditAnywhere, Category = "Settings")
    int32 BoidCount = 500;

    UPROPERTY(EditAnywhere, Category = "Settings")
    FVector SpawnBounds = FVector(1000.0f, 1000.0f, 1000.0f);

    UPROPERTY(EditAnywhere, Category = "Settings")
    FBox WorldBounds;

    UPROPERTY(EditAnywhere, Category = "Settings")
    FBoidSettings Settings;

    UPROPERTY(EditAnywhere, Category = "Settings")
    AActor* TargetActor;

    UPROPERTY(EditAnywhere, Category = "Debug")
    bool bDebugDraw = false;

private:
    TArray<FBoidData> BoidData;
    TArray<FTransform> RenderTransforms;

    float GridCellSize;
    TMap<FIntVector, TArray<int32>> SpatialGrid;

    // Cached for performance so we don't convert Rotator->Quat every tick
    FQuat CachedMeshRotationOffset;

    void InitializeBoids();
    void RebuildGrid();
    FVector CalculateObstacleAvoidance(const FVector& Pos, const FVector& Forward, const UWorld* World) const;
};