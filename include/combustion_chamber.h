#ifndef ATG_ENGINE_SIM_COMBUSTION_CHAMBER_H
#define ATG_ENGINE_SIM_COMBUSTION_CHAMBER_H

#include "scs.h"

#include "piston.h"
#include "gas_system.h"
#include "cylinder_head.h"
#include "units.h"
#include "fuel.h"

class Engine;
class CombustionChamber : public atg_scs::ForceGenerator {
    public:
        // Compression ignition. The ignition module gives the start of the injection instead of a spark.
        struct DieselParameters {
            bool enabled = false;

            // Fuel for one cycle with the rack fully open
            double maxFuel = units::mass(0.140, units::g);

            // How long the injector stays open with the rack fully open, in crankshaft degrees
            double injectionDuration = units::angle(24, units::deg);

            // Time in which the spray mixes with the air at 1000 rpm. It limits the slow second part of the burning.
            double mixingTime = 0.0009 * units::sec;

            // Time in which fuel that is already mixed burns after the ignition. This sudden part makes the knock.
            double premixedBurnTime = 0.00012 * units::sec;

            // The fuel ignites in the hottest place, and the gas system knows only the average temperature
            double hottestPlace = 1.15;

            // Differences between two injections of one cylinder
            double injectionRandomness = 0.04;

            // No two sprays ignite and burn in the same way. Without it the knock would be a pure tone.
            double ignitionRandomness = 0.25;
        };

        struct Parameters {
            Piston *Piston;
            CylinderHead *Head;
            Fuel *Fuel;
            Function *MeanPistonSpeedToTurbulence;

            double StartingPressure;
            double StartingTemperature;
            double CrankcasePressure;

            DieselParameters Diesel;
        };

        struct FlameEvent {
            double lit_n = 0;
            double total_n = 0;
            double percentageLit = 0;
            double efficiency = 1.0;
            double flameSpeed = 0.0;

            double lastVolume = 0.0;
            double travel_x = 0.0;
            double travel_y = 0.0;
            GasSystem::Mix globalMix;
        };

        struct InjectionEvent {
            bool active = false;
            bool ignited = false;
            double fuelLeft = 0.0;
            double injectionRate = 0.0;
            double liquid = 0.0;
            double vapour = 0.0;
            double delay = 0.0;
            double delayScale = 1.0;
            double burnScale = 1.0;
        };

        struct FrictionModelParams {
            double frictionCoeff = 0.06;
            double breakawayFriction = units::force(50, units::N);
            double breakawayFrictionVelocity = units::distance(0.1, units::m);
            double viscousFrictionCoefficient = units::force(20, units::N);
        };

    public:
        CombustionChamber();
        virtual ~CombustionChamber();

        void initialize(const Parameters &params);
        void destroy();
        void setEngine(Engine *engine) { m_engine = engine; }
        virtual void apply(atg_scs::SystemState *system);

        CylinderHead *getCylinderHead() const { return m_head; }
        Piston *getPiston() const { return m_piston; }

        double getFrictionForce() const;
        double getVolume() const;
        double pistonSpeed() const;
        double calculateMeanPistonSpeed() const;
        double calculateFiringPressure() const;

        bool isLit() const { return m_lit; }
        bool popLitLastFrame();

        void ignite();
        void update(double dt);
        void flow(double dt);

        double lastEventAfr() const;

        // 0 = no fuel, 1 = full load
        void setRack(double rack) { m_rack = rack; }
        bool isDiesel() const { return m_diesel.enabled; }

        // How fast the pressure in the cylinder changes. The block turns it into the knock of a diesel engine.
        double getPressureRate() const { return m_pressureRate; }

        double getLastIterationExhaustFlow() const { return m_exhaustFlow; }

        void resetLastTimestepExhaustFlow() { m_lastTimestepTotalExhaustFlow = 0; }
        double getLastTimestepExhaustFlow() const { return m_lastTimestepTotalExhaustFlow; }

        void resetLastTimestepIntakeFlow() { m_lastTimestepTotalIntakeFlow = 0; }
        double getLastTimestepIntakeFlow() const { return m_lastTimestepTotalIntakeFlow; }

        Function *m_meanPistonSpeedToTurbulence;
        GasSystem m_system;
        GasSystem m_intakeRunnerAndManifold;
        GasSystem m_exhaustRunnerAndPrimary;
        FlameEvent m_flameEvent;
        bool m_lit;

        FrictionModelParams m_frictionModel;

        double m_peakTemperature;
        double m_nBurntFuel;

    protected:
        double calculateFrictionForce(double v) const;
        void updateCycleStates();
        void inject();
        void burnDiesel(double dt);

        DieselParameters m_diesel;
        InjectionEvent m_injection;
        double m_rack = 0.0;
        double m_lastPressure = 0.0;
        double m_pressureRate = 0.0;

        double m_intakeFlowRate;
        double m_exhaustFlowRate;

        double m_manifoldToRunnerFlowRate;
        double m_primaryToCollectorFlowRate;
        double m_cylinderCrossSectionSurfaceArea;
        double m_cylinderWidthApproximation;

        double m_lastTimestepTotalExhaustFlow;
        double m_lastTimestepTotalIntakeFlow;
        double m_exhaustFlow;

        double m_crankcasePressure;

        double *m_pressure;
        double *m_pistonSpeed;
        static constexpr int StateSamples = 256;

        bool m_litLastFrame;

        Piston *m_piston;
        CylinderHead *m_head;
        Engine *m_engine;
        Fuel *m_fuel;
};

#endif /* ATG_ENGINE_SIM_COMBUSTION_CHAMBER_H */
