class Config:
    road_width = 0.4

    TURN_SF_MARK_WIDTH = 0.072
    TURN_SF_MARK_LENGTH = 0.5
    ROAD_MARKING_DISTANCE = 0.2
    # 0.3 -0.5 according to regulations
    PRIORITY_SIGN_DISTANCE_INTERVALL = (0.3, 0.5)
    # 0.15-0.25 according to regulations
    TURN_SIGN_DISTANCE_INTERVALL = (0.15, 0.25)
    # 0.05-0.25 according to regulations
    SURFACE_MARKING_DISTANCE_INTERVALL = (0.05, 0.25)
    # 0.075 - 0.125 according to regulations
    SIGN_ROAD_PADDING_INTERVALL = (0.075, 0.125)
    # Distance from a sign model's origin (pole center at ground level) to the
    # front face of its plate. Measured from the *_sign.dae meshes: the plate
    # sits on the model's -x side, its front face at x = -0.006 m.
    SIGN_PLATE_FRONT_OFFSET = 0.006
    # Crosswalk (Reg. 5.7, Abb. 9): stripes are 400 mm long, the pedestrian
    # waiting areas on both roadsides are 450 mm long and centred on the stripes.
    CROSSWALK_STRIPE_LENGTH = 0.4
    CROSSWALK_WAITING_AREA_LENGTH = 0.45
    # 0.3 - 0.5 from the edge of the stripes according to regulations
    CROSSWALK_SIGN_DISTANCE_INTERVALL = (0.3, 0.5)
    # Barred area (Reg. 5.6, Abb. 8): at most 2000 mm long along the outer lane
    # marking, outline 18-20 mm wide, diagonal stripes 36-40 mm wide, separated
    # by 150 mm gaps measured along the lane boundary.
    BARRED_AREA_MAX_LENGTH = 2.0
    BARRED_AREA_OUTLINE_WIDTH = 0.02
    BARRED_AREA_STRIPE_WIDTH = 0.038
    BARRED_AREA_STRIPE_GAP = 0.15

    @staticmethod
    def _interpolate(interval, rand):
        """Map rand in [0, 1] linearly onto the interval.

        Args:
            interval: (lower, upper) bound tuple.
            rand: Position inside the interval; 0 gives lower, 1 gives upper.

        Returns:
            float -- The interpolated value.
        """
        lower, upper = interval
        return lower + (upper - lower) * rand

    @staticmethod
    def get_prio_sign_dist(rand=0.5):
        return Config._interpolate(Config.PRIORITY_SIGN_DISTANCE_INTERVALL, rand)

    @staticmethod
    def get_crosswalk_sign_dist(rand=0.5):
        return Config._interpolate(Config.CROSSWALK_SIGN_DISTANCE_INTERVALL, rand)

    @staticmethod
    def get_turn_sign_dist(rand=0.5):
        return Config._interpolate(Config.TURN_SIGN_DISTANCE_INTERVALL, rand)

    @staticmethod
    def get_surface_mark_dist(rand=0.5):
        return Config._interpolate(Config.SURFACE_MARKING_DISTANCE_INTERVALL, rand)

    @staticmethod
    def get_sign_road_padding(rand=0.5):
        return Config._interpolate(Config.SIGN_ROAD_PADDING_INTERVALL, rand)
