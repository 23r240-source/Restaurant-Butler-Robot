"""Unit tests for ButlerFSM covering all 7 assessment scenarios."""

from restaurant_butler.butler_fsm import ButlerConfig, ButlerFSM


def make_fsm(
    require_kitchen_confirm=True,
    require_table_confirm=True,
    kitchen_timeout_sec=10.0,
    table_timeout_sec=10.0,
    auto_dwell_sec=2.0,
):
    statuses = []
    kitchen_orders = []
    cfg = ButlerConfig(
        require_kitchen_confirm=require_kitchen_confirm,
        require_table_confirm=require_table_confirm,
        kitchen_timeout_sec=kitchen_timeout_sec,
        table_timeout_sec=table_timeout_sec,
        auto_dwell_sec=auto_dwell_sec,
    )
    fsm = ButlerFSM(
        config=cfg,
        status_callback=statuses.append,
        kitchen_order_callback=kitchen_orders.append,
    )
    return fsm, statuses, kitchen_orders


def test_scenario_1_single_order_no_confirmation():
    """Scenario 1: home -> kitchen -> table1 -> home with zero confirmation."""
    fsm, _, _ = make_fsm(
        require_kitchen_confirm=False,
        require_table_confirm=False,
        auto_dwell_sec=2.0,
    )

    accepted, invalid = fsm.submit_orders(['table1'], now_sec=0.0)
    assert accepted == ['table1']
    assert invalid == []
    assert fsm.state == 'NAV_TO_KITCHEN'

    fsm.on_arrived_at_goal(now_sec=5.0)
    assert fsm.state == 'WAIT_KITCHEN'
    fsm.tick(now_sec=7.0)
    assert fsm.state == 'NAV_TO_TABLE'
    assert fsm.current_table == 'table1'

    fsm.on_arrived_at_goal(now_sec=12.0)
    assert fsm.state == 'WAIT_TABLE'
    fsm.tick(now_sec=14.0)
    assert fsm.state == 'RETURN_HOME'

    fsm.on_arrived_at_goal(now_sec=18.0)
    assert fsm.state == 'IDLE'


def test_scenario_2_and_3a_kitchen_timeout_returns_home():
    """Scenarios 2 & 3a: kitchen timeout -> return home directly."""
    fsm, _, kitchen_orders = make_fsm(kitchen_timeout_sec=10.0)

    fsm.submit_orders(['table1'], now_sec=0.0)
    fsm.on_arrived_at_goal(now_sec=3.0)
    assert fsm.state == 'WAIT_KITCHEN'
    assert kitchen_orders[-1] == ['table1']

    fsm.tick(now_sec=12.9)
    assert fsm.state == 'WAIT_KITCHEN'

    fsm.tick(now_sec=13.0)
    assert fsm.state == 'RETURN_HOME'
    assert fsm.goal == fsm.config.home_position

    fsm.on_arrived_at_goal(now_sec=16.0)
    assert fsm.state == 'IDLE'


def test_scenario_2_and_3b_table_timeout_returns_kitchen_then_home():
    """Scenarios 2 & 3b: table timeout after food pickup -> kitchen -> home."""
    fsm, _, _ = make_fsm(table_timeout_sec=10.0)

    fsm.submit_orders(['table1'], now_sec=0.0)
    fsm.on_arrived_at_goal(now_sec=2.0)
    ok, _ = fsm.confirm_kitchen()
    assert ok
    assert fsm.state == 'NAV_TO_TABLE'

    fsm.on_arrived_at_goal(now_sec=5.0)
    assert fsm.state == 'WAIT_TABLE'
    fsm.tick(now_sec=15.0)

    assert fsm.state == 'RETURN_TO_KITCHEN'
    assert fsm.goal == fsm.config.kitchen_position

    fsm.on_arrived_at_goal(now_sec=20.0)
    assert fsm.state == 'RETURN_HOME'
    fsm.on_arrived_at_goal(now_sec=25.0)
    assert fsm.state == 'IDLE'


def test_scenario_4a_cancel_en_route_to_kitchen_goes_home():
    """Scenario 4a: cancel before pickup -> return straight home."""
    fsm, _, _ = make_fsm()
    fsm.submit_orders(['table1'], now_sec=0.0)
    assert fsm.state == 'NAV_TO_KITCHEN'

    ok, _ = fsm.cancel_orders(['table1'])
    assert ok
    assert fsm.state == 'RETURN_HOME'
    fsm.on_arrived_at_goal(now_sec=5.0)
    assert fsm.state == 'IDLE'


def test_scenario_4b_cancel_en_route_to_table_goes_kitchen_then_home():
    """Scenario 4b: cancel after kitchen pickup -> kitchen -> home."""
    fsm, _, _ = make_fsm()
    fsm.submit_orders(['table1'], now_sec=0.0)
    fsm.on_arrived_at_goal(now_sec=2.0)
    fsm.confirm_kitchen()
    assert fsm.state == 'NAV_TO_TABLE'

    ok, _ = fsm.cancel_orders(['table1'])
    assert ok
    assert fsm.state == 'RETURN_TO_KITCHEN'

    fsm.on_arrived_at_goal(now_sec=8.0)
    assert fsm.state == 'RETURN_HOME'
    fsm.on_arrived_at_goal(now_sec=12.0)
    assert fsm.state == 'IDLE'


def test_scenario_5_batch_multiple_tables_all_confirmed():
    """Scenario 5: batch tables 1, 2, 3 -> kitchen -> t1 -> t2 -> t3 -> home."""
    fsm, _, kitchen_orders = make_fsm()
    fsm.submit_orders(['table1', 'table2', 'table3'], now_sec=0.0)
    assert fsm.state == 'NAV_TO_KITCHEN'

    fsm.on_arrived_at_goal(now_sec=3.0)
    assert kitchen_orders[-1] == ['table1', 'table2', 'table3']
    fsm.confirm_kitchen()

    for expected in ('table1', 'table2', 'table3'):
        assert fsm.state == 'NAV_TO_TABLE'
        assert fsm.current_table == expected
        fsm.on_arrived_at_goal(now_sec=10.0)
        assert fsm.state == 'WAIT_TABLE'
        ok, _ = fsm.confirm_table()
        assert ok

    assert fsm.state == 'RETURN_HOME'
    fsm.on_arrived_at_goal(now_sec=30.0)
    assert fsm.state == 'IDLE'


def test_scenario_6_batch_with_unconfirmed_table1_returns_kitchen_then_home():
    """Scenario 6: table1 times out, table2 & table3 confirm -> kitchen -> home."""
    fsm, _, _ = make_fsm(table_timeout_sec=10.0)
    fsm.submit_orders(['table1', 'table2', 'table3'], now_sec=0.0)
    fsm.on_arrived_at_goal(now_sec=2.0)
    fsm.confirm_kitchen()

    # Arrive at table1 and time out
    assert fsm.current_table == 'table1'
    fsm.on_arrived_at_goal(now_sec=5.0)
    fsm.tick(now_sec=15.0)

    # Moves to table2 and table3
    for expected in ('table2', 'table3'):
        assert fsm.state == 'NAV_TO_TABLE'
        assert fsm.current_table == expected
        fsm.on_arrived_at_goal(now_sec=20.0)
        fsm.confirm_table()

    # Unconfirmed table1 food remains -> must visit kitchen before home
    assert fsm.state == 'RETURN_TO_KITCHEN'
    fsm.on_arrived_at_goal(now_sec=35.0)
    assert fsm.state == 'RETURN_HOME'
    fsm.on_arrived_at_goal(now_sec=40.0)
    assert fsm.state == 'IDLE'


def test_scenario_7_batch_cancel_table2_skips_to_table3_then_kitchen_home():
    """Scenario 7: cancel table2 after pickup -> skip table2 -> deliver 1 & 3 -> kitchen -> home."""
    fsm, _, _ = make_fsm()
    fsm.submit_orders(['table1', 'table2', 'table3'], now_sec=0.0)
    fsm.on_arrived_at_goal(now_sec=2.0)
    fsm.confirm_kitchen()

    # Deliver table1
    assert fsm.current_table == 'table1'
    fsm.on_arrived_at_goal(now_sec=5.0)
    fsm.confirm_table()

    # Heading to table2 -> cancel table2
    assert fsm.state == 'NAV_TO_TABLE'
    assert fsm.current_table == 'table2'
    ok, _ = fsm.cancel_orders(['table2'])
    assert ok
    assert fsm.state == 'NAV_TO_TABLE'
    assert fsm.current_table == 'table3'

    # Deliver table3
    fsm.on_arrived_at_goal(now_sec=12.0)
    fsm.confirm_table()

    # Canceled table2 food is still on tray -> return to kitchen then home
    assert fsm.state == 'RETURN_TO_KITCHEN'
    fsm.on_arrived_at_goal(now_sec=18.0)
    assert fsm.state == 'RETURN_HOME'
    fsm.on_arrived_at_goal(now_sec=22.0)
    assert fsm.state == 'IDLE'


def test_generic_custom_tables_and_late_batching():
    """Verify generic N-table configuration and batching orders en route to kitchen."""
    cfg = ButlerConfig(
        table_positions={'vip1': (2.0, 1.0), 'patio4': (-1.0, -2.0)}
    )
    fsm = ButlerFSM(config=cfg)
    accepted, invalid = fsm.submit_orders(['vip1', 'unknown'], now_sec=0.0)
    assert accepted == ['vip1']
    assert invalid == ['unknown']
    assert fsm.state == 'NAV_TO_KITCHEN'

    # Second order arrives while still going to kitchen -> batched into same trip
    accepted2, _ = fsm.submit_orders(['patio4'], now_sec=1.0)
    assert accepted2 == ['patio4']
    assert fsm.active_orders == ['vip1', 'patio4']
