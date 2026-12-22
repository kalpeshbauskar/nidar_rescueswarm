import sys, re

# NOTE: Legacy default force_approximation_scaling_factor=1.0 was UNREALISTIC for multirotors.
# Gazebo WindEffects applies F = k * m * (v_wind - v_link). With k=1.0 at 5 m/s on a 6.60 kg
# quad, it applied ~30.2 N (pegged at MPC_TILTMAX_AIR=25 deg -> 25 deg tilt, drifting downwind).
# Real aerodynamic drag for A=0.1 m^2, Cd=1.0, rho=1.225 kg/m^3 is:
#   F_drag = 0.5 * rho * Cd * A * v^2 = 1.53 N at 5 m/s, 3.92 N at 8 m/s.
# Matching k = F_drag / (m * v):
#   - 6.5959 kg Phase-1 quad: k(5 m/s) = 0.0464, k(8 m/s) = 0.0743
#   - 8.0 kg full-BOM quad  : k(5 m/s) = 0.0383, k(8 m/s) = 0.0613
DEFAULT_REF_MASS_KG = 6.5959
DEFAULT_CD_AREA_M2 = 1.0 * 0.1  # Cd=1.0, frontal area A=0.1 m^2
AIR_DENSITY_KG_M3 = 1.225


def realistic_wind_scaling_factor(speed_mps, mass_kg=DEFAULT_REF_MASS_KG, cd_area=DEFAULT_CD_AREA_M2):
    if speed_mps <= 0.001:
        return 0.0
    f_drag = 0.5 * AIR_DENSITY_KG_M3 * cd_area * (speed_mps ** 2)
    return f_drag / (mass_kg * speed_mps)


def add_wind(sdf_path, speed_mps, direction_x=0.0, scaling_factor=None):
    if speed_mps <= 0.001:
        print(f"[WIND] Zero wind requested ({speed_mps:.1f} m/s). Keeping environment calm and level.")
        return

    if scaling_factor is None:
        scaling_factor = realistic_wind_scaling_factor(speed_mps)
    print(f"[WIND] speed={speed_mps:.2f} m/s, force_approximation_scaling_factor={scaling_factor:.5f}")

    with open(sdf_path, 'r') as f:
        sdf = f.read()
        
    wind_plugin = f"""
    <plugin filename="gz-sim-wind-effects-system" name="gz::sim::systems::WindEffects">
      <force_approximation_scaling_factor>{scaling_factor:.6f}</force_approximation_scaling_factor>
      <horizontal>
        <magnitude>
          <time_for_rise>1</time_for_rise>
          <sin>
            <amplitude_percent>0</amplitude_percent>
            <period>60</period>
          </sin>
          <noise type="none"></noise>
        </magnitude>
        <direction>
          <time_for_rise>1</time_for_rise>
          <sin>
            <amplitude>0</amplitude>
            <period>20</period>
          </sin>
          <noise type="none"></noise>
        </direction>
      </horizontal>
      <vertical>
        <noise type="none"></noise>
      </vertical>
    </plugin>
"""
    # Use constant wind direction (X or Y), speed = speed_mps
    wind_tag = f"""
    <wind>
      <linear_velocity>0 {speed_mps} 0</linear_velocity>
    </wind>
"""
    # Add wind plugin and wind velocity
    sdf = sdf.replace("</world>", wind_plugin + wind_tag + "\n</world>")
    
    # Add <enable_wind>true</enable_wind> ONLY to dynamic models (rescue drones, rotors, and parcels)
    # Exclude static scenery (water, debris, survivors) and sensitive sensor links (camera_link)
    dynamic_links = {"base_link", "rotor_0", "rotor_1", "rotor_2", "rotor_3", "body", "rack_link"}
    def _add_wind_to_link(match):
        tag = match.group(0)
        link_name = match.group(1)
        if link_name in dynamic_links:
            return f'{tag}\n        <enable_wind>true</enable_wind>'
        return tag

    sdf = re.sub(r'<link\s+name="([^"]+)">', _add_wind_to_link, sdf)
    
    with open(sdf_path, 'w') as f:
        f.write(sdf)

if __name__ == '__main__':
    speed = float(sys.argv[1]) if len(sys.argv) > 1 else 0.0
    target_sdf = sys.argv[2] if len(sys.argv) > 2 else 'dual_rescue.sdf'
    scale = float(sys.argv[3]) if len(sys.argv) > 3 else None
    add_wind(target_sdf, speed, scaling_factor=scale)

